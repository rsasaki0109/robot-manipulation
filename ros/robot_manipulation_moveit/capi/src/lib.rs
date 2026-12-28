//! C interface to `robot_manipulation`'s planner, for the MoveIt 2 planner
//! plugin beside it (`../src/planner_manager.cpp`). The header is
//! `../include/robot_manipulation_moveit/capi.h`.
//!
//! A planner is made once from the `robot_description` (and the SRDF, for
//! the self-collision pairs); each request plans between two joint
//! configurations among axis-aligned boxes and returns the trajectory,
//! time-parameterized on the path that was checked (rest to rest along each
//! straight stretch): sampled every `sample_dt_s` and at every corner, so the straight joint
//! motion between two samples is the checked path itself (nothing a time
//! parameterization would round off is left unchecked).
#![allow(unsafe_code)]

use std::ffi::{c_char, c_int, CStr, CString};
use std::path::Path;
use std::sync::Arc;

use glam::{DAffine3, DMat3, DVec3};
use robot_manipulation::tuning::static_problem;
use robot_manipulation::{default_motion_pipeline, Aabb, SerialChain};

/// A loaded arm (opaque to C).
pub struct RmPlanner {
    arm: Arc<SerialChain>,
    names: Vec<CString>,
}

/// A planned trajectory: `n` samples of `dof` joints, `q` row by row, at
/// times `t` (s, the first 0, increasing). Free with [`rm_trajectory_free`].
#[repr(C)]
pub struct RmTrajectory {
    pub n: usize,
    pub dof: usize,
    pub t: *mut f64,
    pub q: *mut f64,
}

fn write_err(err: *mut c_char, len: usize, msg: &str) {
    if err.is_null() || len == 0 {
        return;
    }
    let b = msg.as_bytes();
    let k = b.len().min(len - 1);
    // SAFETY: the caller gives `len` writable bytes at `err`
    unsafe {
        std::ptr::copy_nonoverlapping(b.as_ptr(), err.cast::<u8>(), k);
        *err.add(k) = 0;
    }
}

fn text<'a>(p: *const c_char) -> Option<&'a str> {
    // SAFETY: the caller passes a NUL-terminated string or null
    (!p.is_null())
        .then(|| unsafe { CStr::from_ptr(p) }.to_str().ok())
        .flatten()
}

/// Loads the arm from `base` to `tip` of the URDF text `urdf`, its
/// collision meshes found through `AMENT_PREFIX_PATH`, and its
/// self-collision pairs from the SRDF text `srdf` (or sampled, if null).
/// Returns null, with a message in `err`, on failure.
///
/// # Safety
///
/// Pointers are null or valid as described above, from this library where
/// they are its own.
#[no_mangle]
pub unsafe extern "C" fn rm_planner_new(
    urdf: *const c_char,
    srdf: *const c_char,
    base: *const c_char,
    tip: *const c_char,
    err: *mut c_char,
    err_len: usize,
) -> *mut RmPlanner {
    let (Some(urdf), Some(base), Some(tip)) = (text(urdf), text(base), text(tip)) else {
        write_err(err, err_len, "urdf, base and tip are needed (UTF-8)");
        return std::ptr::null_mut();
    };
    let arm = match SerialChain::from_urdf_beside(urdf, Some((base, tip)), Path::new(".")) {
        Ok(a) => a,
        Err(e) => {
            write_err(err, err_len, &e.to_string());
            return std::ptr::null_mut();
        }
    };
    let arm = match text(srdf) {
        Some(s) => match arm.with_srdf_self_collision(s) {
            Ok(a) => a,
            Err(e) => {
                write_err(err, err_len, &e.to_string());
                return std::ptr::null_mut();
            }
        },
        None => arm.with_self_collision(1000, 1),
    };
    let names = arm
        .joints
        .iter()
        .map(|j| CString::new(j.name.clone()).unwrap_or_default())
        .collect();
    Box::into_raw(Box::new(RmPlanner {
        arm: Arc::new(arm),
        names,
    }))
}

/// The arm's number of joints.
///
/// # Safety
///
/// Pointers are null or valid as described above, from this library where
/// they are its own.
#[no_mangle]
pub unsafe extern "C" fn rm_planner_dof(p: *const RmPlanner) -> usize {
    // SAFETY: `p` came from `rm_planner_new`
    unsafe { p.as_ref() }.map_or(0, |p| p.arm.joints.len())
}

/// The name of joint `i` (valid while the planner lives), or null.
///
/// # Safety
///
/// Pointers are null or valid as described above, from this library where
/// they are its own.
#[no_mangle]
pub unsafe extern "C" fn rm_planner_joint_name(p: *const RmPlanner, i: usize) -> *const c_char {
    // SAFETY: `p` came from `rm_planner_new`
    unsafe { p.as_ref() }
        .and_then(|p| p.names.get(i))
        .map_or(std::ptr::null(), |n| n.as_ptr())
}

/// Frees a planner.
///
/// # Safety
///
/// Pointers are null or valid as described above, from this library where
/// they are its own.
#[no_mangle]
pub unsafe extern "C" fn rm_planner_free(p: *mut RmPlanner) {
    if !p.is_null() {
        // SAFETY: `p` came from `rm_planner_new` and is freed once
        drop(unsafe { Box::from_raw(p) });
    }
}

/// Plans from `start` to `goal` (`dof` each, in the planner's joint
/// order) among `n_boxes` axis-aligned boxes (`min_x min_y min_z max_x
/// max_y max_z` each, in the base link's frame), and time-parameterizes the
/// path within the joints' `velocity` and `acceleration` limits, from
/// rest to rest along each straight stretch, sampled every `sample_dt_s`
/// and at each corner of the path. Returns 0 and fills `out`, or
/// a negative code with a message in `err`: -1 bad input, -2 no plan
/// (the message says why).
///
/// # Safety
///
/// Pointers are null or valid as described above, from this library where
/// they are its own.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn rm_plan(
    p: *const RmPlanner,
    start: *const f64,
    goal: *const f64,
    boxes: *const f64,
    n_boxes: usize,
    velocity: *const f64,
    acceleration: *const f64,
    sample_dt_s: f64,
    seed: u64,
    out: *mut RmTrajectory,
    err: *mut c_char,
    err_len: usize,
) -> c_int {
    // SAFETY: `p` came from `rm_planner_new`
    let Some(p) = (unsafe { p.as_ref() }) else {
        write_err(err, err_len, "no planner");
        return -1;
    };
    let dof = p.arm.joints.len();
    if start.is_null()
        || goal.is_null()
        || velocity.is_null()
        || acceleration.is_null()
        || out.is_null()
        || (boxes.is_null() && n_boxes > 0)
        || sample_dt_s.partial_cmp(&0.0) != Some(std::cmp::Ordering::Greater)
    {
        write_err(err, err_len, "null input, or sample_dt_s <= 0");
        return -1;
    }
    // SAFETY: the caller gives arrays of the documented lengths
    let (start, goal, vel, acc) = unsafe {
        (
            std::slice::from_raw_parts(start, dof).to_vec(),
            std::slice::from_raw_parts(goal, dof).to_vec(),
            std::slice::from_raw_parts(velocity, dof).to_vec(),
            std::slice::from_raw_parts(acceleration, dof).to_vec(),
        )
    };
    let boxes = boxes_from(boxes, n_boxes);
    let problem = static_problem(&p.arm, &boxes, start, goal);
    let decision = default_motion_pipeline(seed).decide(&problem);
    let Some(sel) = decision.selected() else {
        let why = problem.diagnose().summary();
        write_err(err, err_len, &format!("no plan. {why}"));
        return -2;
    };
    let vertices: Vec<Vec<f64>> = sel
        .candidate
        .solution
        .waypoints
        .iter()
        .map(|w| w.q.clone())
        .collect();
    let (t, q) = timed(&vertices, &vel, &acc, sample_dt_s);
    let n = t.len();
    let q: Vec<f64> = q.into_iter().flatten().collect();
    let t = Box::into_raw(t.into_boxed_slice()).cast::<f64>();
    let q = Box::into_raw(q.into_boxed_slice()).cast::<f64>();
    // SAFETY: `out` is non-null and writable
    unsafe { *out = RmTrajectory { n, dof, t, q } };
    0
}

/// A goal configuration for a pose of the tip link: `target` is its pose
/// in the base link's frame (rotation row by row, then the translation: 12
/// numbers), or only its position (`target[9..12]`) when `position_only`.
/// Full-pose IK (damped least squares) from `seed` (`dof` numbers, the
/// start) and from random configurations, `attempts` in all; a solution
/// counts within `position_tol_m` and `orientation_tol_rad` and free of the
/// `n_boxes` boxes (as in [`rm_plan`]) and of self-collision. Of the first
/// few found, the one nearest `seed` in joint space is written to `out_q`.
/// Returns 0, or -1 bad input, -2 none found (with a message in `err`).
///
/// # Safety
///
/// Pointers are null or valid as described above, from this library where
/// they are its own.
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub unsafe extern "C" fn rm_pose_goal(
    p: *const RmPlanner,
    target: *const f64,
    position_only: c_int,
    seed: *const f64,
    boxes: *const f64,
    n_boxes: usize,
    position_tol_m: f64,
    orientation_tol_rad: f64,
    attempts: usize,
    rng_seed: u64,
    out_q: *mut f64,
    err: *mut c_char,
    err_len: usize,
) -> c_int {
    // SAFETY: `p` came from `rm_planner_new`
    let Some(p) = (unsafe { p.as_ref() }) else {
        write_err(err, err_len, "no planner");
        return -1;
    };
    if target.is_null() || seed.is_null() || out_q.is_null() || (boxes.is_null() && n_boxes > 0) {
        write_err(err, err_len, "null input");
        return -1;
    }
    let dof = p.arm.joints.len();
    // SAFETY: the caller gives arrays of the documented lengths
    let (t, seed) = unsafe {
        (
            std::slice::from_raw_parts(target, 12),
            std::slice::from_raw_parts(seed, dof).to_vec(),
        )
    };
    let boxes = boxes_from(boxes, n_boxes);
    let pose = DAffine3::from_mat3_translation(
        DMat3::from_cols(
            DVec3::new(t[0], t[3], t[6]),
            DVec3::new(t[1], t[4], t[7]),
            DVec3::new(t[2], t[5], t[8]),
        ),
        DVec3::new(t[9], t[10], t[11]),
    );
    let arm = &p.arm;
    let free =
        |q: &[f64]| static_problem(arm, &boxes, q.to_vec(), q.to_vec()).static_clearance(q) > 0.0;
    let mut state = rng_seed ^ 0x9E37_79B9_7F4A_7C15;
    let mut next = || {
        // SplitMix64
        state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        (z ^ (z >> 31)) as f64 / u64::MAX as f64
    };
    let mut found: Vec<Vec<f64>> = Vec::new();
    let (mut best_pos, mut best_rot) = (f64::INFINITY, f64::INFINITY);
    for k in 0..attempts.max(1) {
        let start: Vec<f64> = if k == 0 {
            seed.clone()
        } else {
            arm.joints
                .iter()
                .map(|j| j.lower + (j.upper - j.lower) * next())
                .collect()
        };
        let (q, pos, rot) = if position_only != 0 {
            match arm.solve_position_ik(pose.translation, &start, 200) {
                Ok((q, e)) => (q, e, 0.0),
                Err(_) => continue,
            }
        } else {
            match arm.solve_pose_ik(pose, &start, 200) {
                Ok(s) => (s.q, s.position_error_m, s.orientation_error_rad),
                Err(_) => continue,
            }
        };
        best_pos = best_pos.min(pos);
        best_rot = best_rot.min(rot);
        if pos <= position_tol_m && rot <= orientation_tol_rad && free(&q) {
            found.push(q);
            if found.len() >= 4 {
                break;
            }
        }
    }
    let dist = |q: &[f64]| -> f64 { q.iter().zip(&seed).map(|(a, b)| (a - b).abs()).sum() };
    let Some(q) = found.into_iter().min_by(|a, b| dist(a).total_cmp(&dist(b))) else {
        write_err(
            err,
            err_len,
            &format!(
                "no collision-free IK solution in {attempts} attempts (closest: {:.2e} m, {:.2e} rad)",
                best_pos, best_rot
            ),
        );
        return -2;
    };
    // SAFETY: `out_q` holds `dof` numbers
    unsafe { std::ptr::copy_nonoverlapping(q.as_ptr(), out_q, dof) };
    0
}

fn boxes_from(boxes: *const f64, n_boxes: usize) -> Vec<Aabb> {
    if n_boxes == 0 {
        return vec![];
    }
    // SAFETY: the callers check `boxes` holds 6 * n_boxes numbers
    unsafe { std::slice::from_raw_parts(boxes, 6 * n_boxes) }
        .chunks(6)
        .map(|b| Aabb {
            min_m: DVec3::new(b[0], b[1], b[2]),
            max_m: DVec3::new(b[3], b[4], b[5]),
        })
        .collect()
}

/// Frees the arrays of a trajectory [`rm_plan`] filled.
///
/// # Safety
///
/// Pointers are null or valid as described above, from this library where
/// they are its own.
#[no_mangle]
pub unsafe extern "C" fn rm_trajectory_free(tr: *mut RmTrajectory) {
    // SAFETY: `tr` was filled by `rm_plan` and is freed once
    let Some(tr) = (unsafe { tr.as_mut() }) else {
        return;
    };
    if !tr.t.is_null() {
        // SAFETY: allocated in `rm_plan` as boxed slices of these lengths
        unsafe {
            drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(
                tr.t, tr.n,
            )));
            drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(
                tr.q,
                tr.n * tr.dof,
            )));
        }
    }
    tr.t = std::ptr::null_mut();
    tr.q = std::ptr::null_mut();
    tr.n = 0;
}

/// The path through `vertices` (straight joint motion between them), timed:
/// from rest to rest along each straight stretch (consecutive collinear
/// vertices merged), as fast as the joints' `velocity` and `acceleration`
/// limits allow (a trapezoidal profile, or a triangle where it is short).
/// Sampled every `sample_dt` and at each vertex where the arm stops, so the
/// straight joint motion between two samples is the path itself. Returns
/// the times (the first 0) and the joints at them.
fn timed(
    vertices: &[Vec<f64>],
    velocity: &[f64],
    acceleration: &[f64],
    sample_dt: f64,
) -> (Vec<f64>, Vec<Vec<f64>>) {
    // the corners: drop repeats and vertices in line with their neighbours
    let mut corners: Vec<&Vec<f64>> = vec![&vertices[0]];
    for v in &vertices[1..] {
        let last = *corners.last().unwrap();
        if v.iter().zip(last).all(|(a, b)| (a - b).abs() < 1e-12) {
            continue;
        }
        if corners.len() >= 2 {
            let prev = corners[corners.len() - 2];
            let d1: Vec<f64> = last.iter().zip(prev).map(|(a, b)| a - b).collect();
            let d2: Vec<f64> = v.iter().zip(last).map(|(a, b)| a - b).collect();
            let dot: f64 = d1.iter().zip(&d2).map(|(a, b)| a * b).sum();
            let n1 = d1.iter().map(|x| x * x).sum::<f64>().sqrt();
            let n2 = d2.iter().map(|x| x * x).sum::<f64>().sqrt();
            if dot > (1.0 - 1e-9) * n1 * n2 {
                corners.pop();
            }
        }
        corners.push(v);
    }
    // each stretch: s from 0 to 1 at a trapezoidal rate
    struct Stretch<'a> {
        from: &'a [f64],
        to: &'a [f64],
        t0: f64,
        v: f64,
        a: f64,
        ramp: f64,
        end: f64,
    }
    let mut stretches = Vec::new();
    let mut t0 = 0.0;
    for w in corners.windows(2) {
        let (v, a) = w[0]
            .iter()
            .zip(w[1])
            .zip(velocity.iter().zip(acceleration))
            .fold(
                (f64::INFINITY, f64::INFINITY),
                |(v, a), ((x, y), (vj, aj))| {
                    let d = (y - x).abs();
                    if d > 0.0 {
                        (v.min(vj / d), a.min(aj / d))
                    } else {
                        (v, a)
                    }
                },
            );
        // a triangle when full speed is out of reach within the stretch
        let v = v.min(a.sqrt());
        let ramp = v / a;
        let end = ramp + 1.0 / v;
        stretches.push(Stretch {
            from: w[0],
            to: w[1],
            t0,
            v,
            a,
            ramp,
            end,
        });
        t0 += end;
    }
    let at = |t: f64| -> Vec<f64> {
        let Some(st) = stretches.iter().find(|st| t <= st.t0 + st.end) else {
            return corners.last().unwrap().to_vec();
        };
        let u = (t - st.t0).max(0.0);
        let s = if u < st.ramp {
            0.5 * st.a * u * u
        } else if u > st.end - st.ramp {
            let r = st.end - u;
            1.0 - 0.5 * st.a * r * r
        } else {
            0.5 * st.a * st.ramp * st.ramp + st.v * (u - st.ramp)
        };
        let s = s.clamp(0.0, 1.0);
        st.from
            .iter()
            .zip(st.to)
            .map(|(x, y)| x + (y - x) * s)
            .collect()
    };
    let mut times: Vec<f64> = (0..)
        .map(|k| f64::from(k) * sample_dt)
        .take_while(|&x| x < t0)
        .chain(stretches.iter().map(|st| st.t0 + st.end))
        .collect();
    times.sort_by(f64::total_cmp);
    times.dedup_by(|a, b| (*a - *b).abs() < 1e-9);
    let q = times.iter().map(|&t| at(t)).collect();
    (times, q)
}

#[cfg(test)]
mod tests {
    use super::{rm_planner_dof, rm_planner_free, rm_planner_new, rm_pose_goal, timed};
    use std::ffi::CString;

    const ARM: &str = r#"<robot name="two">
  <link name="base"/><link name="a"><collision><geometry><cylinder radius="0.02" length="0.3"/></geometry><origin xyz="0 0 0.15"/></collision></link>
  <link name="b"><collision><geometry><cylinder radius="0.02" length="0.3"/></geometry><origin xyz="0 0 0.15"/></collision></link><link name="tip"/>
  <joint name="j1" type="revolute"><parent link="base"/><child link="a"/><axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="1"/></joint>
  <joint name="j2" type="revolute"><parent link="a"/><child link="b"/><origin xyz="0 0 0.3"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" velocity="1"/></joint>
  <joint name="t" type="fixed"><parent link="b"/><child link="tip"/><origin xyz="0 0 0.3"/></joint>
</robot>"#;

    #[test]
    fn a_reachable_position_gives_a_goal_that_reaches_it() {
        let (urdf, base, tip) = (
            CString::new(ARM).unwrap(),
            CString::new("base").unwrap(),
            CString::new("tip").unwrap(),
        );
        let mut err = [0 as std::ffi::c_char; 256];
        unsafe {
            let p = rm_planner_new(
                urdf.as_ptr(),
                std::ptr::null(),
                base.as_ptr(),
                tip.as_ptr(),
                err.as_mut_ptr(),
                err.len(),
            );
            assert!(!p.is_null());
            assert_eq!(rm_planner_dof(p), 2);
            // the tip at q = (0.5, 1.0)
            let q = [0.5_f64, 1.0];
            let tip_at = |q: &[f64]| {
                let r = 0.3 * q[1].sin();
                [r * q[0].cos(), r * q[0].sin(), 0.3 + 0.3 * q[1].cos()]
            };
            let x = tip_at(&q);
            let mut target = [0.0; 12];
            target[9..].copy_from_slice(&x);
            let mut out = [0.0; 2];
            let rc = rm_pose_goal(
                p,
                target.as_ptr(),
                1,
                [0.0, 0.0].as_ptr(),
                std::ptr::null(),
                0,
                1e-4,
                1e-3,
                50,
                7,
                out.as_mut_ptr(),
                err.as_mut_ptr(),
                err.len(),
            );
            assert_eq!(rc, 0);
            let y = tip_at(&out);
            assert!((0..3).all(|k| (x[k] - y[k]).abs() < 1e-4), "{x:?} {y:?}");
            rm_planner_free(p);
        }
    }

    #[test]
    fn stretches_go_rest_to_rest_within_the_limits_and_stay_on_the_path() {
        let path = vec![
            vec![0.0, 0.0],
            vec![0.5, 0.0],
            vec![1.0, 0.0],  // in line: merged
            vec![1.0, 0.02], // short: a triangle
        ];
        let (v, a) = ([2.0, 1.0], [4.0, 2.0]);
        let (t, q) = timed(&path, &v, &a, 0.01);
        // 1 rad on joint 0: 0.5 s ramp to 2 rad/s covers 0.5 rad, then
        // 0.0 s cruise, 0.5 s ramp down: 1.0 s; 0.02 rad on joint 1 at
        // 2 rad/s²: 2 * sqrt(0.02 / 2) = 0.2 s
        assert!(
            (t.last().unwrap() - 1.2).abs() < 1e-9,
            "{}",
            t.last().unwrap()
        );
        assert!(
            t.iter().any(|&x| (x - 1.0).abs() < 1e-9),
            "the corner is sampled"
        );
        assert_eq!(q.last().unwrap(), &vec![1.0, 0.02]);
        for k in 1..q.len() {
            let dt = t[k] - t[k - 1];
            for j in 0..2 {
                assert!((q[k][j] - q[k - 1][j]).abs() <= v[j] * dt + 1e-9);
            }
            // on the path: the first stretch keeps joint 1 at 0, the second joint 0 at 1
            assert!(q[k][1] == 0.0 || (q[k][0] - 1.0).abs() < 1e-12);
        }
    }
}
