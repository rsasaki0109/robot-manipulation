//! The interactive simulation's WebAssembly module (`web/site`).
//!
//! The page sends a JSON request and reads a JSON reply through linear
//! memory: `alloc` a buffer, write the request into it, `call` it (the
//! buffer is consumed) and read `out_len` bytes at `out_ptr`. No bindings
//! generator is involved, so a plain `cargo build --target
//! wasm32-unknown-unknown` builds it. [`handle`] is the same interface for
//! native tests.
//!
//! Every motion is planned by this crate: transits by
//! `default_motion_pipeline` (RRT-Connect, retimed and certified), grasps by
//! `default_grasp_pipeline` and the reachability certifier, poses by the
//! Panda's pose IK, and the active-grasping actions by
//! `ObjectBelief::choose_action` against a hidden true state. The towel in
//! the Cloth tab is the library's `Cloth`, stepped every frame by the page
//! through [`cloth_step`] with the fingertips wherever the arm has them.

use std::cell::{Cell, RefCell};
use std::sync::Arc;

use glam::{DAffine3, DMat3, DQuat, DVec3};
use robot_foresight::{
    AgentForecast, ForecastSet, HybridPipeline, SplitMix64, TimedState, TrajectoryMode,
};
use robot_manipulation::tuning::{panda, panda_scenes, static_problem};
use robot_manipulation::{
    action_reading, aligned_by_jaws, default_motion_pipeline, joints_at, limit_use, retime_samples,
    sample_at, Aabb, ActivePolicy, AntipodalGraspSampler, AntipodalQualityCritic, BarObject, Cloth,
    ClothMove, DirectJointProposer, GraspOutcome, GraspProblem, HandEvent, JointRateLimits,
    JointTrajectory, JointWaypoint, ManipAction, MotionCertifier, MotionDurationCritic,
    ObjectBelief, ObjectState, ParallelGripper, PointCloud, ReachabilityCertifier, Reading,
    SerialChain, TwoHandScript, AIR_DENSITY, ROLLOUT_FPS,
};
use serde_json::{json, Value};

mod two_arms;
mod urdf_page;

/// Sample period (s) of the motions sent to the page.
const DT: f64 = 1.0 / 30.0;
/// The Panda's ready configuration.
const HOME: [f64; 7] = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];
/// Jaw opening (m) of the Panda's open gripper.
const OPEN_M: f64 = 0.08;

type Res<T> = Result<T, String>;

/// The Panda with its tool frame turned so that tool x is the jaws'
/// closing direction, the convention of [`robot_manipulation::GraspCandidate`]
/// and [`TopDownGrasp`] (the Panda's fingers slide along its TCP's y axis).
fn jaw_chain() -> SerialChain {
    let mut arm = panda();
    arm.tool *= DAffine3::from_rotation_z(std::f64::consts::FRAC_PI_2);
    arm
}

/// Where the second Panda stands (m): across the table from the first,
/// facing it, for the Cloth tab's two-handed moves.
const ARM2_BASE_X: f64 = 1.05;

fn second_arm() -> SerialChain {
    let mut arm = jaw_chain();
    arm.base = DAffine3::from_translation(DVec3::new(ARM2_BASE_X, 0.0, 0.0))
        * DAffine3::from_rotation_z(std::f64::consts::PI);
    arm
}

thread_local! {
    static ARM: Arc<SerialChain> = Arc::new(jaw_chain());
    static ARM2: Arc<SerialChain> = Arc::new(second_arm());
    static OUT: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
    static ACTIVE: RefCell<Option<Active>> = const { RefCell::new(None) };
    static CLOTH: RefCell<ClothSim> = RefCell::new(ClothSim::new());
}

fn arm() -> Arc<SerialChain> {
    ARM.with(Arc::clone)
}

fn arm2() -> Arc<SerialChain> {
    ARM2.with(Arc::clone)
}

/// A buffer of `len` bytes for a request.
#[no_mangle]
pub extern "C" fn alloc(len: usize) -> *mut u8 {
    let mut v = Vec::<u8>::with_capacity(len.max(1));
    let p = v.as_mut_ptr();
    std::mem::forget(v);
    p
}

/// Handles the request of `len` bytes at `ptr` (a buffer from [`alloc`],
/// which this frees) and returns the length of the reply.
///
/// # Safety
///
/// `ptr` must come from `alloc(len)` and hold `len` written bytes.
#[no_mangle]
pub unsafe extern "C" fn call(ptr: *mut u8, len: usize) -> usize {
    // SAFETY: the caller passes a buffer from `alloc(len)`, fully written.
    let bytes = unsafe { Vec::from_raw_parts(ptr, len, len.max(1)) };
    let reply = match std::str::from_utf8(&bytes) {
        Ok(s) => handle(s),
        Err(e) => json!({ "error": e.to_string() }).to_string(),
    };
    OUT.with(|o| {
        *o.borrow_mut() = reply.into_bytes();
        o.borrow().len()
    })
}

/// Where the last reply starts.
#[no_mangle]
pub extern "C" fn out_ptr() -> *const u8 {
    OUT.with(|o| o.borrow().as_ptr())
}

/// Answers one JSON request (`{"cmd": ..., ...}`) with a JSON reply, or
/// `{"error": ...}`.
#[must_use]
pub fn handle(request: &str) -> String {
    let reply = serde_json::from_str::<Value>(request)
        .map_err(|e| e.to_string())
        .and_then(|req| {
            let cmd = req["cmd"].as_str().unwrap_or("").to_owned();
            if let Some(reply) = urdf_page::handle(&cmd, &req) {
                return reply;
            }
            if let Some(reply) = two_arms::handle(&cmd, &req) {
                return reply;
            }
            match cmd.as_str() {
                "init" => Ok(init()),
                "fk" => fk(&req),
                "check" => check(&req),
                "diagnose" => diagnose(&req),
                "ik" => ik_request(&req),
                "plan" => plan_request(&req),
                "plan_reach" => plan_reach(&req),
                "plan_hand" => plan_hand(&req),
                "bench_pair" => bench_pair(&req),
                "bench_plan" => bench_plan(&req),
                "path_clearance" => path_clearance(&req),
                "pick_place" => pick_place(&req),
                "active_reset" => active_reset(&req),
                "active_state" => with_active(|a| Ok(a.state())),
                "active_choose" => with_active(|a| Ok(a.choose())),
                "active_do" => active_do(&req),
                "cloth_reset" => cloth_reset(&req),
                "cloth_materials" => Ok(json!(MATERIALS
                    .iter()
                    .map(|m| json!({ "name": m.name, "blurb": m.blurb }))
                    .collect::<Vec<_>>())),
                "cloth_state" => Ok(CLOTH.with(|c| c.borrow().state())),
                "cloth_plan" => cloth_plan(&req),
                "cloth_spread" => Ok(cloth_spread()),
                "cloth_rollout" => cloth_rollout(&req),
                "cloth_two_plan" => cloth_two_plan(&req),
                "cloth_two_begin" => cloth_two_begin(),
                "cloth_two_add" => cloth_two_add(&req),
                "cloth_two_check" => cloth_two_check(&req),
                "cloth_two" => cloth_two(&req),
                "cloth_flip" => cloth_flip(&req),
                _ => Err(format!("unknown command {cmd:?}")),
            }
        });
    match reply {
        Ok(v) => v.to_string(),
        Err(e) => json!({ "error": e }).to_string(),
    }
}

// ---------------------------------------------------------------- helpers

fn floats(v: &Value) -> Res<Vec<f64>> {
    v.as_array()
        .ok_or("expected an array of numbers")?
        .iter()
        .map(|x| x.as_f64().ok_or_else(|| "expected a number".to_owned()))
        .collect()
}

fn vec3(v: &Value) -> Res<DVec3> {
    let f = floats(v)?;
    if f.len() != 3 {
        return Err("expected [x, y, z]".into());
    }
    Ok(DVec3::new(f[0], f[1], f[2]))
}

fn joints(v: &Value, arm: &SerialChain) -> Res<Vec<f64>> {
    let q = floats(v)?;
    arm.check_q(&q).map_err(|e| e.to_string())?;
    Ok(q)
}

fn boxes(v: &Value) -> Res<Vec<Aabb>> {
    let Some(list) = v.as_array() else {
        return Ok(Vec::new());
    };
    list.iter()
        .map(|b| {
            Ok(Aabb {
                min_m: vec3(&b["min"])?,
                max_m: vec3(&b["max"])?,
            })
        })
        .collect()
}

fn box_json(b: &Aabb) -> Value {
    json!({ "min": b.min_m.to_array(), "max": b.max_m.to_array() })
}

/// A finite number for JSON (infinite clearance is sent as 1e9).
fn finite(x: f64) -> f64 {
    if x.is_finite() {
        x
    } else {
        1e9
    }
}

/// Rotation (column-major 3x3) and translation of a frame, 12 numbers.
fn frame_json(t: &DAffine3) -> Vec<f64> {
    let m = t.matrix3.to_cols_array();
    let mut out = m.to_vec();
    out.extend(t.translation.to_array());
    out
}

fn pose7(t: &DAffine3) -> [f64; 7] {
    let q = DQuat::from_mat3(&t.matrix3);
    [
        t.translation.x,
        t.translation.y,
        t.translation.z,
        q.x,
        q.y,
        q.z,
        q.w,
    ]
}

fn dist(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// A tool pose whose z (the approach) points straight down and whose x
/// (the jaws' closing direction) is at `yaw`.
fn top_down(p: DVec3, yaw: f64) -> DAffine3 {
    let z = DVec3::NEG_Z;
    let x = DVec3::new(yaw.cos(), yaw.sin(), 0.0);
    DAffine3 {
        matrix3: DMat3::from_cols(x, z.cross(x), z),
        translation: p,
    }
}

/// Pose IK from `seed`, then from home and random restarts; the first
/// solution within 1 mm and 0.01 rad.
fn ik(arm: &SerialChain, target: DAffine3, seed: &[f64]) -> Res<Vec<f64>> {
    let mut seeds = vec![seed.to_vec(), HOME.to_vec()];
    let mut rng = SplitMix64::new(7);
    for _ in 0..12 {
        seeds.push(
            arm.joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect(),
        );
    }
    let mut best = f64::INFINITY;
    for s in seeds {
        if let Ok(r) = arm.solve_pose_ik(target, &s, 300) {
            if r.position_error_m < 1e-3 && r.orientation_error_rad < 1e-2 {
                return Ok(r.q);
            }
            best = best.min(r.position_error_m);
        }
    }
    Err(format!("no IK solution (closest {:.0} mm off)", 1e3 * best))
}

/// Pose IK from several seeds (`near`, `seed`, home, random restarts),
/// keeping the solution nearest `near` (in joint space): where IK alone
/// would return whichever twisted posture it found first.
fn ik_near(arm: &SerialChain, target: DAffine3, seed: &[f64], near: &[f64]) -> Res<Vec<f64>> {
    let mut seeds = vec![near.to_vec(), seed.to_vec(), HOME.to_vec()];
    let mut rng = SplitMix64::new(11);
    for _ in 0..12 {
        seeds.push(
            arm.joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect(),
        );
    }
    seeds
        .iter()
        .filter_map(|s| arm.solve_pose_ik(target, s, 300).ok())
        .filter(|r| r.position_error_m < 1e-3 && r.orientation_error_rad < 1e-2)
        .map(|r| r.q)
        .min_by(|a, b| dist(a, near).total_cmp(&dist(b, near)))
        .map_or_else(|| ik(arm, target, seed), Ok)
}

/// A posture with the hand level and forward, toward `p`: the one hard
/// scenes keep near.
fn level_posture(p: DVec3) -> Vec<f64> {
    vec![p.y.atan2(p.x), 0.4, 0.0, -2.0, 0.0, 0.83, 0.785]
}

/// One leg of a motion: joint samples every [`DT`], the jaw opening at its
/// ends, and the object's pose per sample while it moves.
struct Segment {
    label: String,
    q: Vec<Vec<f64>>,
    opening: [f64; 2],
    object: Option<Vec<[f64; 7]>>,
}

impl Segment {
    fn json(&self) -> Value {
        json!({
            "label": self.label,
            "q": self.q,
            "opening": self.opening,
            "object": self.object,
        })
    }
}

fn segments_json(s: &[Segment]) -> Value {
    Value::Array(s.iter().map(Segment::json).collect())
}

/// Joint-space interpolation over `secs` (eased), without the first sample.
fn lerp_q(from: &[f64], to: &[f64], secs: f64) -> Vec<Vec<f64>> {
    let n = (secs / DT).ceil().max(1.0) as usize;
    (1..=n)
        .map(|i| {
            let s = i as f64 / n as f64;
            let s = 0.5 - 0.5 * (std::f64::consts::PI * s).cos();
            from.iter().zip(to).map(|(a, b)| a + (b - a) * s).collect()
        })
        .collect()
}

/// A straight tool move from the current pose to `to` over `secs`, by IK
/// at every sample seeded with the last.
fn tool_line(arm: &SerialChain, q: &[f64], to: DAffine3, secs: f64) -> Res<Vec<Vec<f64>>> {
    let from = arm.end_effector(q);
    let (r0, r1) = (
        DQuat::from_mat3(&from.matrix3),
        DQuat::from_mat3(&to.matrix3),
    );
    let n = (secs / DT).ceil().max(1.0) as usize;
    let poses = (1..=n).map(|i| {
        let s = i as f64 / n as f64;
        let s = 0.5 - 0.5 * (std::f64::consts::PI * s).cos();
        DAffine3 {
            matrix3: DMat3::from_quat(r0.slerp(r1, s)),
            translation: from.translation.lerp(to.translation, s),
        }
    });
    tool_path(arm, q, poses)
}

/// Joint samples that put the tool at each of `poses` in turn, by IK
/// seeded with the last.
fn tool_path(
    arm: &SerialChain,
    q: &[f64],
    poses: impl IntoIterator<Item = DAffine3>,
) -> Res<Vec<Vec<f64>>> {
    let mut out = Vec::new();
    let mut seed = q.to_vec();
    for pose in poses {
        let r = arm
            .solve_pose_ik(pose, &seed, 100)
            .map_err(|e| e.to_string())?;
        if r.position_error_m > 2e-3 {
            // fall back to a fresh solution (and a jump the page will show)
            seed = ik(arm, pose, &seed)?;
        } else {
            seed = r.q;
        }
        out.push(seed.clone());
    }
    Ok(out)
}

/// A planned transit, sampled every [`DT`].
fn transit(
    arm: &Arc<SerialChain>,
    scene: &[Aabb],
    from: &[f64],
    to: &[f64],
    seed: u64,
) -> Res<(Vec<Vec<f64>>, Value)> {
    let p = static_problem(arm, scene, from.to_vec(), to.to_vec());
    if p.static_clearance(to) <= 0.0 || p.static_clearance(from) <= 0.0 {
        return Err(p.diagnose().summary());
    }
    let d = default_motion_pipeline(seed).decide(&p);
    let Some(sel) = d.selected() else {
        return Err(format!(
            "no collision-free path found. {}",
            p.diagnose().summary()
        ));
    };
    let traj = &sel.candidate.solution;
    let (t0, t1) = (traj.start_t_s(), traj.end_t_s());
    let n = ((t1 - t0) / DT).ceil().max(1.0) as usize;
    let q: Vec<Vec<f64>> = (1..=n)
        .filter_map(|i| traj.q_at((t0 + i as f64 * DT).min(t1)))
        .collect();
    let way: Vec<&Vec<f64>> = traj.waypoints.iter().map(|w| &w.q).collect();
    let length: f64 = way.windows(2).map(|w| dist(w[0], w[1])).sum();
    let info = json!({
        "proposer": sel.candidate.proposer,
        "duration_s": traj.duration_s(),
        "path_rad": length,
        "waypoints": way.len(),
    });
    Ok((q, info))
}

// ---------------------------------------------------------------- hard scenes

/// A scene with narrow passages, and tool positions to reach in it (the
/// hand level, its approach [`HARD_APPROACH`], closing along
/// [`HARD_CLOSING`]): the arm starts at `start`, the goal is `goal`.
struct HardScene {
    name: &'static str,
    boxes: Vec<Aabb>,
    poses: Vec<[f64; 3]>,
    start: usize,
    goal: usize,
}

const HARD_APPROACH: [f64; 3] = [1.0, 0.0, 0.0];
const HARD_CLOSING: [f64; 3] = [0.0, 1.0, 0.0];

fn bx(min: [f64; 3], max: [f64; 3]) -> Aabb {
    Aabb {
        min_m: DVec3::from(min),
        max_m: DVec3::from(max),
    }
}

/// Cubbies: a 3 x 3 cabinet open toward the arm, each cell 28 cm wide and
/// 26 cm tall, the hand 21 cm across.
fn hard_scenes() -> Vec<HardScene> {
    let table = bx([0.3, -0.8, -0.05], [1.1, 0.8, 0.0]);
    let (x0, w, h, d, t) = (0.6, 0.28, 0.26, 0.3, 0.015);
    let (y0, y1, z1) = (-1.5 * w, 1.5 * w, 3.0 * h);
    let mut cub = vec![table, bx([x0 + d, y0, 0.0], [x0 + d + t, y1, z1])];
    for i in 0..4 {
        let y = y0 + w * f64::from(i);
        cub.push(bx([x0, y - t / 2.0, 0.0], [x0 + d, y + t / 2.0, z1]));
    }
    for k in 0..4 {
        let z = h * f64::from(k);
        let lo = if k == 0 { 0.0 } else { z - t / 2.0 };
        cub.push(bx([x0, y0, lo], [x0 + d, y1, z + t / 2.0]));
    }
    let cells = vec![
        [0.70, -w, 0.5 * h + 0.02],
        [0.70, w, 2.5 * h],
        [0.70, w, 0.5 * h + 0.02],
        [0.70, -w, 2.5 * h],
        [0.72, 0.0, 2.5 * h],
        [0.70, 0.0, 0.5 * h + 0.02],
    ];
    vec![HardScene {
        name: "cubbies",
        boxes: cub,
        poses: cells,
        start: 0,
        goal: 1,
    }]
}

// ---------------------------------------------------------------- commands

fn init() -> Value {
    let arm = arm();
    let x = arm.tool.matrix3.x_axis;
    let hulls: Vec<Value> = arm
        .hulls
        .iter()
        .map(|h| {
            let n = h.vertices_m.len().max(1) as f64;
            let c = h.vertices_m.iter().copied().sum::<DVec3>() / n;
            // the fingers: small hulls near the tool point
            let finger = if h.vertices_m.len() < 40 && c.dot(arm.tool.matrix3.z_axis) > 0.15 {
                c.dot(x).signum()
            } else {
                0.0
            };
            json!({
                "link": h.link,
                "name": h.link_name,
                "finger": finger,
                "vertices": h.vertices_m.iter().flat_map(|v| v.to_array()).collect::<Vec<_>>(),
                "faces": h.faces.iter().flatten().collect::<Vec<_>>(),
            })
        })
        .collect();
    let mut scenes: Vec<Value> = panda_scenes()
        .iter()
        .map(|(name, b)| json!({ "name": name, "boxes": b.iter().map(box_json).collect::<Vec<_>>() }))
        .collect();
    for h in hard_scenes() {
        scenes.push(json!({
            "name": h.name,
            "boxes": h.boxes.iter().map(box_json).collect::<Vec<_>>(),
            "poses": h.poses,
            "start": h.start,
            "goal": h.goal,
            "approach": HARD_APPROACH,
            "closing": HARD_CLOSING,
        }));
    }
    json!({
        "dof": arm.dof(),
        "limits": arm.joints.iter().map(|j| [j.lower, j.upper]).collect::<Vec<_>>(),
        "home": HOME,
        "hulls": hulls,
        "jaw_axis": x.to_array(),
        "open_m": OPEN_M,
        "arm2_base": [ARM2_BASE_X, 0.0, 0.0],
        "scenes": scenes,
    })
}

fn fk(req: &Value) -> Res<Value> {
    let arm = if req["arm"].as_u64() == Some(2) {
        arm2()
    } else {
        arm()
    };
    let q = joints(&req["q"], &arm)?;
    Ok(json!({
        "links": arm.link_frames(&q).iter().map(frame_json).collect::<Vec<_>>(),
        "tool": frame_json(&arm.end_effector(&q)),
    }))
}

fn check(req: &Value) -> Res<Value> {
    let arm = arm();
    let q = joints(&req["q"], &arm)?;
    let scene = boxes(&req["boxes"])?;
    let p = static_problem(&arm, &scene, q.clone(), q.clone());
    let c = p.static_clearance(&q);
    let contacts = if c <= 0.0 { p.contacts(&q) } else { Vec::new() };
    Ok(json!({ "clearance": finite(c), "colliding": c <= 0.0, "contacts": contacts }))
}

/// Why a plan from `start` to `goal` fails or is hard: what each touches,
/// what blocks the straight motion (see `MotionProblem::diagnose`).
fn diagnose(req: &Value) -> Res<Value> {
    let arm = arm();
    let start = joints(&req["start"], &arm)?;
    let goal = joints(&req["goal"], &arm)?;
    let scene = boxes(&req["boxes"])?;
    let d = static_problem(&arm, &scene, start, goal).diagnose();
    let mut v = serde_json::to_value(&d).map_err(|e| e.to_string())?;
    v["summary"] = json!(d.summary());
    Ok(v)
}

fn ik_request(req: &Value) -> Res<Value> {
    let arm = arm();
    let seed = joints(&req["seed"], &arm)?;
    let pos = vec3(&req["pos"])?;
    let target = match (req.get("approach"), req.get("closing")) {
        (Some(a), Some(c)) => {
            let z = vec3(a)?.normalize();
            let x = vec3(c)?;
            let x = (x - z * x.dot(z)).normalize();
            DAffine3 {
                matrix3: DMat3::from_cols(x, z.cross(x), z),
                translation: pos,
            }
        }
        _ => top_down(pos, req["yaw"].as_f64().unwrap_or(0.0)),
    };
    let q = if req.get("level_near").and_then(Value::as_bool) == Some(true) {
        ik_near(&arm, target, &seed, &level_posture(pos))?
    } else {
        ik(&arm, target, &seed)?
    };
    Ok(json!({ "q": q }))
}

fn plan_request(req: &Value) -> Res<Value> {
    let arm = arm();
    let start = joints(&req["start"], &arm)?;
    let goal = joints(&req["goal"], &arm)?;
    let scene = boxes(&req["boxes"])?;
    let seed = req["seed"].as_u64().unwrap_or(1);
    let (q, mut info) = transit(&arm, &scene, &start, &goal, seed)?;
    let paced = cell_paced(
        &arm,
        &start,
        vec![Segment {
            label: String::new(),
            q,
            opening: [OPEN_M, OPEN_M],
            object: None,
        }],
    );
    let q = paced.into_iter().next().map(|s| s.q).unwrap_or_default();
    info["duration_s"] = json!(q.len() as f64 * DT);
    let tool: Vec<[f64; 3]> = q
        .iter()
        .map(|q| arm.end_effector(q).translation.to_array())
        .collect();
    Ok(json!({ "q": q, "tool_path": tool, "info": info }))
}

/// How far (m) a reach backs the hand out of where it is, and comes in
/// to the goal, along the hand's approach axis.
const REACH_RETREAT_M: f64 = 0.24;

/// A reach into a narrow place, the way a cell would program it: the hand
/// backs straight out along its approach axis, a planned transit takes it
/// to the same distance in front of the goal, and it goes straight in.
/// Every leg is checked continuously; where a straight leg is not clear,
/// the whole motion is planned as one transit instead.
fn plan_reach(req: &Value) -> Res<Value> {
    let arm = arm();
    let start = joints(&req["start"], &arm)?;
    let scene = boxes(&req["boxes"])?;
    let seed = req["seed"].as_u64().unwrap_or(1);
    let z = vec3(&req["approach"])?.normalize();
    let x = vec3(&req["closing"])?;
    let x = (x - z * x.dot(z)).normalize();
    let goal = DAffine3 {
        matrix3: DMat3::from_cols(x, z.cross(x), z),
        translation: vec3(&req["pos"])?,
    };
    let problem = static_problem(&arm, &scene, start.clone(), start.clone());
    let clear = |from: &[f64], path: &[Vec<f64>]| {
        let mut a = from.to_vec();
        path.iter().all(|b| {
            let ok = problem.segment_is_clear(&a, b, 0.0, 0.1);
            a.clone_from(b);
            ok
        })
    };
    let secs = REACH_RETREAT_M / 0.12;
    let legs = (|| -> Res<Option<[Vec<Vec<f64>>; 3]>> {
        let here = arm.end_effector(&start);
        let back = DAffine3 {
            matrix3: here.matrix3,
            translation: here.translation - here.matrix3.z_axis * REACH_RETREAT_M,
        };
        let out = tool_line(&arm, &start, back, secs)?;
        let out_end = out.last().cloned().unwrap_or_else(|| start.clone());
        let front = DAffine3 {
            matrix3: goal.matrix3,
            translation: goal.translation - z * REACH_RETREAT_M,
        };
        let q_front = ik_near(&arm, front, &out_end, &out_end)?;
        let inward = tool_line(&arm, &q_front, goal, secs)?;
        if !clear(&start, &out) || !clear(&q_front, &inward) {
            return Ok(None);
        }
        // across the front: the hand slid straight there if that is clear,
        // else a planned transit
        let front_from = arm.end_effector(&out_end);
        let span = (front.translation - front_from.translation).length();
        let slide = tool_line(&arm, &out_end, front, (span / 0.2).max(0.6))
            .ok()
            .filter(|path| {
                let jumps = path.windows(2).all(|w| dist(&w[0], &w[1]) < 0.2);
                jumps && clear(&out_end, path)
            });
        let (mid, inward) = match slide {
            Some(path) => {
                let end = path.last().cloned().unwrap_or_else(|| out_end.clone());
                let inward = tool_line(&arm, &end, goal, secs)?;
                if !clear(&end, &inward) {
                    return Ok(None);
                }
                (path, inward)
            }
            None => (transit(&arm, &scene, &out_end, &q_front, seed)?.0, inward),
        };
        Ok(Some([out, mid, inward]))
    })();
    let (segs, how) = match legs {
        Ok(Some([out, mid, inward])) => {
            let seg = |label: &str, q: Vec<Vec<f64>>| Segment {
                label: label.into(),
                q,
                opening: [OPEN_M, OPEN_M],
                object: None,
            };
            (
                vec![seg("out", out), seg("across", mid), seg("in", inward)],
                "out, across, in",
            )
        }
        _ => {
            let q_goal = ik_near(&arm, goal, &start, &level_posture(goal.translation))?;
            let (q, _) = transit(&arm, &scene, &start, &q_goal, seed)?;
            (
                vec![Segment {
                    label: String::new(),
                    q,
                    opening: [OPEN_M, OPEN_M],
                    object: None,
                }],
                "one transit",
            )
        }
    };
    let paced = cell_paced(&arm, &start, segs);
    let q: Vec<Vec<f64>> = paced.into_iter().flat_map(|s| s.q).collect();
    let way: Vec<&[f64]> = std::iter::once(start.as_slice())
        .chain(q.iter().map(Vec::as_slice))
        .collect();
    let length: f64 = way.windows(2).map(|w| dist(w[0], w[1])).sum();
    let tool: Vec<[f64; 3]> = q
        .iter()
        .map(|q| arm.end_effector(q).translation.to_array())
        .collect();
    let info = json!({
        "proposer": how,
        "duration_s": q.len() as f64 * DT,
        "path_rad": length,
    });
    Ok(json!({ "q": q, "tool_path": tool, "info": info }))
}

/// How far (m) the hand of [`plan_hand`] may be seen from its forecast
/// before the arm is replanned, and how much longer (s) a hand still
/// resting past its forecast is then expected to rest.
const SEEN_OFF_M: f64 = 0.02;
const REST_AGAIN_S: f64 = 1.0;

/// How long (s) the hand of [`plan_hand`] takes to withdraw, and how far
/// (m).
const HAND_LEAVE_S: f64 = 0.5;
const HAND_RISE_M: f64 = 0.6;

/// The way the hand at `at` withdraws: level, away from the arm's base.
fn hand_away(at: DVec3) -> DVec3 {
    DVec3::new(at.x, at.y, 0.0)
        .try_normalize()
        .unwrap_or(DVec3::X)
}

/// Where the hand of [`plan_hand`] is at `t_s`: still at `at` until
/// `leave_s`, then withdrawn level, away from the arm.
fn hand_at(at: DVec3, leave_s: f64, t_s: f64) -> DVec3 {
    at + hand_away(at) * HAND_RISE_M * ((t_s - leave_s) / HAND_LEAVE_S).clamp(0.0, 1.0)
}

/// That hand as the planner knows it: a forecast with one mode.
fn hand_forecast(at: DVec3, leave_s: f64, radius_m: f64) -> ForecastSet {
    let state = |t_s: f64, moving: bool| TimedState {
        t_s,
        position_m: hand_at(at, leave_s, t_s),
        velocity_mps: if moving {
            hand_away(at) * HAND_RISE_M / HAND_LEAVE_S
        } else {
            DVec3::ZERO
        },
    };
    ForecastSet {
        created_at_s: 0.0,
        horizon_s: leave_s + 30.0,
        agents: vec![AgentForecast {
            agent_id: 1,
            radius_m,
            half_height_m: 0.0,
            sigma0_m: 0.01,
            sigma_growth_mps: 0.0,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: vec![
                    state(0.0, false),
                    state(leave_s, false),
                    state(leave_s + HAND_LEAVE_S, true),
                    state(leave_s + 30.0, false),
                ],
            }],
        }],
    }
}

/// Plans `start` to `goal` among `boxes` with a hand in the workspace
/// (`hand`: `{pos, leave_s, radius}`): it rests at `pos` and withdraws
/// level, away from the arm, at `leave_s`, and the planner is told so. The arm is planned at
/// a real cell's pace (the hand's clock is not slowed), and the same query
/// planned blind to the hand is checked against it. Joints and the hand's
/// centre every [`DT`], and how the two plans fare.
fn plan_hand(req: &Value) -> Res<Value> {
    let start = joints(&req["start"], &arm())?;
    let goal = joints(&req["goal"], &arm())?;
    let scene = boxes(&req["boxes"])?;
    let seed = req["seed"].as_u64().unwrap_or(1);
    let h = &req["hand"];
    let at = DVec3::from_array(vec3(&h["pos"])?.to_array());
    let leave_s = h["leave_s"].as_f64().unwrap_or(2.0).clamp(0.0, 10.0);
    let radius_m = h["radius"].as_f64().unwrap_or(0.06).clamp(0.02, 0.2);
    // the joints at the cell's pace, so the plan's times are the cell's
    let mut slow = (*arm()).clone();
    let limits = cell_limits();
    for (j, v) in slow.joints.iter_mut().zip(&limits.velocity) {
        j.max_velocity = v * ONE_ARM_SHARE;
    }
    let slow = Arc::new(slow);
    let mut p = static_problem(&slow, &scene, start.clone(), goal.clone());
    if p.static_clearance(&goal) <= 0.0 {
        return Err(p.diagnose().summary());
    }
    p.forecast = Arc::new(hand_forecast(at, leave_s, radius_m));
    p.max_duration_s = leave_s + 20.0;
    if p.agent_clearance(&goal, leave_s + HAND_LEAVE_S + 1.0) <= 0.0 {
        return Err("the goal is where the hand withdraws to".into());
    }
    if p.agent_clearance(&start, 0.0) <= 0.0 {
        return Err("the arm starts inside the hand".into());
    }
    // `around: false` leaves the arm only the straight path, timed to the
    // hand (the default pipeline without its forecast detour)
    let around_ok = req["around"].as_bool().unwrap_or(true);
    let pipeline = |seed: u64| {
        if around_ok {
            default_motion_pipeline(seed)
        } else {
            HybridPipeline::new(seed)
                .with_proposer(DirectJointProposer::default())
                .with_critic(1.0, MotionDurationCritic)
                .with_certifier(MotionCertifier::default())
        }
    };
    let d = pipeline(seed).decide(&p);
    let Some(sel) = d.selected() else {
        return Err(format!(
            "no path keeps clear of the hand and the scene: {}",
            d.summary()
        ));
    };
    let first = sel.candidate.solution.clone();
    // The hand as it actually goes: as forecast, unless `actual_leave_s`
    // says it leaves later or sooner.
    let actual_leave = h["actual_leave_s"]
        .as_f64()
        .unwrap_or(leave_s)
        .clamp(0.0, 15.0);
    let replan = req["replan"].as_bool().unwrap_or(true);
    let mut real = p.clone();
    real.forecast = Arc::new(hand_forecast(at, actual_leave, radius_m));
    // Played every DT against the hand as it goes. Where the hand is seen
    // more than SEEN_OFF_M from where it was forecast, it is forecast
    // again from what is seen (still where it rested: resting another
    // REST_AGAIN_S; on its way: leaving when its progress says it left),
    // and the arm is replanned from where it will be one step later (the
    // plan takes a step). Where no plan is found the arm holds still and
    // tries again every step.
    let (mut traj, mut expected_leave) = (first.clone(), leave_s);
    let (mut q, mut hand, mut events) = (Vec::new(), Vec::new(), Vec::new());
    let mut closest = f64::INFINITY;
    let mut holding = false;
    let mut replans = 0usize;
    let mut proposer = sel.candidate.proposer.clone();
    let end_by = actual_leave + HAND_LEAVE_S + 20.0;
    let mut i = 0usize;
    loop {
        i += 1;
        let t = i as f64 * DT;
        let seen = hand_at(at, actual_leave, t);
        let off = seen.distance(hand_at(at, expected_leave, t));
        // once at the goal there is nothing left to replan
        let parked = !holding
            && t >= traj.end_t_s()
            && dist(&traj.q_at(t).unwrap_or_default(), &goal) < 1e-6;
        let retry = holding && i.is_multiple_of(3);
        if replan && !parked && replans < 40 && (retry || off > SEEN_OFF_M) {
            if off > SEEN_OFF_M {
                let gone = seen.distance(at);
                expected_leave = if gone < 1e-6 {
                    t + REST_AGAIN_S
                } else {
                    t - gone / HAND_RISE_M * HAND_LEAVE_S
                };
            }
            let t0 = t + DT;
            let q0 = traj.q_at(t0).unwrap_or_else(|| goal.clone());
            let mut rp = p.clone();
            rp.start_q = q0.clone();
            rp.start_t_s = t0;
            rp.forecast = Arc::new(hand_forecast(at, expected_leave, radius_m));
            rp.max_duration_s = expected_leave + 20.0;
            if off > SEEN_OFF_M {
                replans += 1;
            }
            let found = pipeline(seed + i as u64)
                .decide(&rp)
                .selected()
                .map(|e| (e.candidate.solution.clone(), e.candidate.proposer.clone()));
            holding = found.is_none();
            let event = if let Some((tr, by)) = found {
                traj = tr;
                proposer = by.clone();
                json!({ "t_s": t, "proposer": by, "hand_leaves_s": expected_leave })
            } else {
                traj = JointTrajectory {
                    waypoints: vec![JointWaypoint { t_s: t0, q: q0 }],
                };
                json!({ "t_s": t, "proposer": null, "hand_leaves_s": expected_leave })
            };
            // a run of failed tries is one event
            if !(holding
                && events
                    .last()
                    .is_some_and(|e: &Value| e["proposer"].is_null()))
            {
                events.push(event);
            }
        }
        let qi = traj.q_at(t).unwrap_or_else(|| goal.clone());
        closest = closest.min(real.agent_clearance(&qi, t));
        let arrived = !holding && t >= traj.end_t_s() && dist(&qi, &goal) < 1e-6;
        hand.push(seen.to_array());
        q.push(qi);
        if (arrived && t >= actual_leave.max(expected_leave) + HAND_LEAVE_S + 0.3) || t > end_by {
            break;
        }
    }
    let arrived_s = q
        .iter()
        .position(|qi| dist(qi, &goal) < 1e-6)
        .map(|k| (k + 1) as f64 * DT);
    let tool: Vec<[f64; 3]> = q
        .iter()
        .map(|q| slow.end_effector(q).translation.to_array())
        .collect();
    // a plan played to the end against the hand as it goes: when it hits
    let hits = |b: &JointTrajectory| {
        let m = (b.end_t_s() / (DT / 4.0)).ceil() as usize;
        (0..=m).map(|i| i as f64 * DT / 4.0).find(|&t| {
            b.q_at(t)
                .is_some_and(|qb: Vec<f64>| real.agent_clearance(&qb, t) <= 0.0)
        })
    };
    // the first plan, never replanned
    let kept = (actual_leave != leave_s).then(|| json!({ "hits_hand_at_s": hits(&first) }));
    // the same query planned without the forecast
    let mut blind_p = p.clone();
    blind_p.forecast = Arc::new(ForecastSet::empty(0.0));
    let blind = default_motion_pipeline(seed)
        .decide(&blind_p)
        .into_solution()
        .map(|b| {
            let hit = hits(&b);
            // its joints every DT, up to where it hits the hand
            let until = hit.unwrap_or(b.end_t_s());
            let q: Vec<Vec<f64>> = (1..=(until / DT).ceil().max(1.0) as usize)
                .filter_map(|i| b.q_at((i as f64 * DT).min(until)))
                .collect();
            let hand: Vec<[f64; 3]> = (1..=q.len())
                .map(|i| hand_at(at, actual_leave, i as f64 * DT).to_array())
                .collect();
            json!({ "duration_s": b.end_t_s(), "hits_hand_at_s": hit, "q": q, "hand": hand })
        });
    // why the route around the hand was not taken, where it was not
    let around = d
        .proposer_failures
        .iter()
        .find(|f| f.proposer == "forecast_detour")
        .map(|f| f.error.clone());
    let info = json!({
        "proposer": sel.candidate.proposer,
        "last_proposer": proposer,
        "around_failed": around,
        "duration_s": first.end_t_s(),
        "wait_s": first.wait_time_s(),
        "arrived_s": arrived_s,
        "closest_m": finite(closest),
        "replans": events,
        "kept": kept,
        "blind": blind,
    });
    Ok(json!({ "q": q, "hand": hand, "tool_path": tool, "info": info }))
}

/// A random query for the in-page benchmark: a start and a goal drawn
/// uniformly within the joint limits, both clear of `boxes` and the arm
/// itself (as in the repository's benchmark).
fn bench_pair(req: &Value) -> Res<Value> {
    let arm = arm();
    let scene = boxes(&req["boxes"])?;
    let mut rng = SplitMix64::new(req["seed"].as_u64().unwrap_or(1));
    let p = static_problem(&arm, &scene, vec![0.0; 7], vec![0.0; 7]);
    let mut free = || {
        (0..1000).find_map(|_| {
            let q: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            (p.static_clearance(&q) > 0.0).then_some(q)
        })
    };
    let (Some(start), Some(goal)) = (free(), free()) else {
        return Err("no free configuration in this scene".into());
    };
    Ok(json!({ "start": start, "goal": goal }))
}

/// Plans `start` to `goal` among `boxes` with the library's default
/// pipeline and nothing more (the page times this call): the path's
/// waypoints and the proposer that won.
fn bench_plan(req: &Value) -> Res<Value> {
    let arm = arm();
    let start = joints(&req["start"], &arm)?;
    let goal = joints(&req["goal"], &arm)?;
    let scene = boxes(&req["boxes"])?;
    let p = static_problem(&arm, &scene, start, goal);
    let d = default_motion_pipeline(req["seed"].as_u64().unwrap_or(1)).decide(&p);
    let sel = d.selected().ok_or("no collision-free path found")?;
    let way: Vec<&Vec<f64>> = sel
        .candidate
        .solution
        .waypoints
        .iter()
        .map(|w| &w.q)
        .collect();
    Ok(json!({ "waypoints": way, "proposer": sel.candidate.proposer }))
}

/// Checks a path apart from the planner: its clearance from `boxes` and
/// itself measured every 0.01 rad (largest joint step) along each edge.
/// The least clearance (m), the configurations measured and the tool's
/// path (one point every 0.05 rad, for drawing).
fn path_clearance(req: &Value) -> Res<Value> {
    let arm = arm();
    let scene = boxes(&req["boxes"])?;
    let way = req["waypoints"]
        .as_array()
        .ok_or("waypoints: expected an array")?
        .iter()
        .map(|q| joints(q, &arm))
        .collect::<Res<Vec<_>>>()?;
    let first = way.first().ok_or("waypoints: empty")?;
    let p = static_problem(&arm, &scene, first.clone(), first.clone());
    let (mut least, mut measured) = (p.static_clearance(first), 1usize);
    let mut tool = vec![arm.end_effector(first).translation.to_array()];
    for w in way.windows(2) {
        let span = w[0]
            .iter()
            .zip(&w[1])
            .map(|(a, b)| (b - a).abs())
            .fold(0.0, f64::max);
        let n = (span / 0.01).ceil().max(1.0) as usize;
        let every = (n / (span / 0.05).ceil().max(1.0) as usize).max(1);
        for k in 1..=n {
            let u = k as f64 / n as f64;
            let q: Vec<f64> = w[0]
                .iter()
                .zip(&w[1])
                .map(|(a, b)| a + u * (b - a))
                .collect();
            least = least.min(p.static_clearance(&q));
            measured += 1;
            if k % every == 0 || k == n {
                tool.push(arm.end_effector(&q).translation.to_array());
            }
        }
    }
    Ok(json!({ "clearance_m": finite(least), "measured": measured, "tool_path": tool }))
}

/// Grasps the box `object`, lifts it, carries it to `place` (x, y on the
/// same surface) and sets it down.
fn pick_place(req: &Value) -> Res<Value> {
    let arm = arm();
    let q0 = joints(&req["q"], &arm)?;
    let scene = boxes(&req["boxes"])?;
    let shape = Shape::from_json(&req["object"])?;
    let place = floats(&req["place"])?;
    if place.len() != 2 {
        return Err("place: expected [x, y]".into());
    }
    let seed = req["seed"].as_u64().unwrap_or(1);
    let mut with_object = scene.clone();
    with_object.push(shape.aabb());

    let gp = GraspProblem {
        cloud: Arc::new(shape.cloud(0.01)),
        chain: arm.clone(),
        seed_q: q0.clone(),
        max_width_m: OPEN_M - 0.005,
        friction_coefficient: 0.4,
        pregrasp_offset_m: 0.12,
    };
    let pipeline = HybridPipeline::new(seed)
        .with_proposer(AntipodalGraspSampler {
            attempts: 400,
            max_candidates: 40,
            ..AntipodalGraspSampler::default()
        })
        .with_critic(1.0, AntipodalQualityCritic)
        .with_certifier(ReachabilityCertifier::default());
    let decision = pipeline.decide(&gp);
    let sampled = decision.evaluated.len();
    let mut candidates: Vec<_> = decision
        .evaluated
        .iter()
        .filter(|e| e.is_selectable())
        .map(|e| e.candidate.solution)
        .collect();
    if let Some(s) = decision.selected() {
        candidates.insert(0, s.candidate.solution);
    }
    let certified = candidates.len();
    if certified == 0 {
        return Err(if sampled == 0 {
            "no antipodal grasp: the object is wider than the jaws open".into()
        } else {
            "no grasp the arm can reach".into()
        });
    }
    // the palm must clear the object and the fingers the table
    candidates.retain(|g| shape.hand_clears(&gp.cloud, g));
    if candidates.is_empty() {
        return Err(format!(
            "{certified} reachable grasps, but in each the palm would hit the object or the fingers the table"
        ));
    }
    let certifier = ReachabilityCertifier::default();
    let mut last_err = String::new();
    for g in candidates.iter().take(6) {
        let Ok(cfg) = certifier.grasp_configurations(&gp, g) else {
            continue;
        };
        match pick_with(
            &arm,
            &scene,
            &with_object,
            &q0,
            g,
            &cfg,
            shape.frame(),
            place[0],
            place[1],
            seed,
        ) {
            Ok((segs, end)) => {
                return Ok(json!({
                    "segments": segments_json(&cell_paced(&arm, &q0, segs)),
                    "grasp": {
                        "center": g.center_m.to_array(),
                        "closing": g.closing_axis.to_array(),
                        "approach": g.approach_axis.to_array(),
                        "width": g.width_m,
                    },
                    "candidates": candidates.len(),
                    "certified": certified,
                    "sampled": sampled,
                    "object_end": pose7(&end),
                }));
            }
            Err(e) => last_err = e,
        }
    }
    Err(format!("no grasp could be carried out: {last_err}"))
}

#[allow(clippy::too_many_arguments)]
fn pick_with(
    arm: &Arc<SerialChain>,
    scene: &[Aabb],
    with_object: &[Aabb],
    q0: &[f64],
    g: &robot_manipulation::GraspCandidate,
    cfg: &robot_manipulation::GraspConfigurations,
    obj: DAffine3,
    px: f64,
    py: f64,
    seed: u64,
) -> Res<(Vec<Segment>, DAffine3)> {
    let centre = obj.translation;
    let mut segs = Vec::new();
    let (q_pre, q_grasp) = (cfg.pregrasp_q.clone(), cfg.grasp_q.clone());
    let (reach, _) =
        transit(arm, with_object, q0, &q_pre, seed).map_err(|e| format!("reach: {e}"))?;
    segs.push(Segment {
        label: "reach the pre-grasp (planned around the object too)".into(),
        q: reach,
        opening: [OPEN_M, OPEN_M],
        object: None,
    });
    segs.push(Segment {
        label: "approach".into(),
        q: lerp_q(&q_pre, &q_grasp, 0.8),
        opening: [OPEN_M, OPEN_M],
        object: None,
    });
    let width = g.width_m;
    segs.push(Segment {
        label: "close the jaws".into(),
        q: vec![q_grasp.clone(); (0.4 / DT) as usize],
        opening: [OPEN_M, width],
        object: None,
    });
    let tool_grasp = arm.end_effector(&q_grasp);
    let held = tool_grasp.inverse() * obj;
    let carried = |qs: &[Vec<f64>]| -> Vec<[f64; 7]> {
        qs.iter()
            .map(|q| pose7(&(arm.end_effector(q) * held)))
            .collect()
    };
    let mut lift_pose = tool_grasp;
    lift_pose.translation.z += 0.15;
    let lift = tool_line(arm, &q_grasp, lift_pose, 0.9)?;
    let q_lift = lift.last().cloned().unwrap_or(q_grasp.clone());
    segs.push(Segment {
        label: "lift".into(),
        object: Some(carried(&lift)),
        q: lift,
        opening: [width, width],
    });
    let shift = DVec3::new(px - centre.x, py - centre.y, 0.0);
    let mut above = lift_pose;
    above.translation += shift;
    let q_above = ik(arm, above, &q_lift).map_err(|e| format!("place: {e}"))?;
    let (carry, _) =
        transit(arm, scene, &q_lift, &q_above, seed + 1).map_err(|e| format!("carry: {e}"))?;
    segs.push(Segment {
        label: "carry (the held object is not collision-checked)".into(),
        object: Some(carried(&carry)),
        q: carry,
        opening: [width, width],
    });
    let mut down = tool_grasp;
    down.translation += shift;
    let lower = tool_line(arm, &q_above, down, 0.9)?;
    let q_down = lower.last().cloned().unwrap_or(q_above.clone());
    segs.push(Segment {
        label: "set it down".into(),
        object: Some(carried(&lower)),
        q: lower,
        opening: [width, width],
    });
    segs.push(Segment {
        label: "release".into(),
        q: vec![q_down.clone(); (0.3 / DT) as usize],
        opening: [width, OPEN_M],
        object: None,
    });
    segs.push(Segment {
        label: "retreat".into(),
        q: tool_line(arm, &q_down, above, 0.7)?,
        opening: [OPEN_M, OPEN_M],
        object: None,
    });
    let end = arm.end_effector(&q_down) * held;
    Ok((segs, end))
}

// ---------------------------------------------------------- objects

/// Depth (m) of the Panda's fingers from the palm to the tool point, less a
/// little margin: object surface farther back than this along the approach
/// would be inside the hand.
const FINGER_DEPTH_M: f64 = 0.04;
/// Lowest grasp centre (m) above the table: the fingers' own width.
const MIN_GRASP_Z_M: f64 = 0.008;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Box,
    Cylinder,
    Sphere,
}

/// An object on the table: a box (`size` its edges), an upright cylinder
/// (`size.x` its diameter, `size.z` its height) or a sphere (`size.x` its
/// diameter), turned by `yaw` about the vertical.
#[derive(Clone, Copy, Debug)]
struct Shape {
    kind: Kind,
    size: DVec3,
    centre: DVec3,
    yaw: f64,
}

impl Shape {
    fn from_json(v: &Value) -> Res<Self> {
        let kind = match v["shape"].as_str().unwrap_or("box") {
            "box" => Kind::Box,
            "cylinder" => Kind::Cylinder,
            "sphere" => Kind::Sphere,
            other => return Err(format!("unknown shape {other:?}")),
        };
        let mut size = vec3(&v["size"])?;
        match kind {
            Kind::Cylinder => size.y = size.x,
            Kind::Sphere => size = DVec3::splat(size.x),
            Kind::Box => {}
        }
        if size.min_element() <= 0.005 || size.max_element() > 0.4 {
            return Err("object sizes must be between 0.5 and 40 cm".into());
        }
        Ok(Self {
            kind,
            size,
            centre: vec3(&v["center"])?,
            yaw: v["yaw"].as_f64().unwrap_or(0.0),
        })
    }

    fn frame(&self) -> DAffine3 {
        DAffine3::from_rotation_translation(DQuat::from_rotation_z(self.yaw), self.centre)
    }

    /// The axis-aligned box around it, an obstacle for the reach.
    fn aabb(&self) -> Aabb {
        let r = DMat3::from_rotation_z(self.yaw);
        let h = 0.5 * self.size;
        let half = match self.kind {
            Kind::Box => DVec3::new(
                r.x_axis.x.abs() * h.x + r.y_axis.x.abs() * h.y,
                r.x_axis.y.abs() * h.x + r.y_axis.y.abs() * h.y,
                h.z,
            ),
            Kind::Cylinder | Kind::Sphere => h,
        };
        Aabb {
            min_m: self.centre - half,
            max_m: self.centre + half,
        }
    }

    /// Surface points with outward normals, about `spacing` apart.
    fn cloud(&self, spacing: f64) -> PointCloud {
        let mut local = match self.kind {
            Kind::Box => PointCloud::sample_box(DVec3::ZERO, self.size, spacing),
            Kind::Cylinder => {
                let (r, h) = (0.5 * self.size.x, self.size.z);
                let mut c = PointCloud::default();
                let around = ((std::f64::consts::TAU * r / spacing).ceil() as usize).max(12);
                let up = ((h / spacing).ceil() as usize).max(2);
                for i in 0..around {
                    let a = std::f64::consts::TAU * i as f64 / around as f64;
                    let n = DVec3::new(a.cos(), a.sin(), 0.0);
                    for j in 0..=up {
                        c.points
                            .push(n * r + DVec3::Z * (-0.5 * h + h * j as f64 / up as f64));
                        c.normals.push(n);
                    }
                }
                let rings = ((r / spacing).ceil() as usize).max(1);
                for k in 0..=rings {
                    let rr = r * k as f64 / rings as f64;
                    let m = ((std::f64::consts::TAU * rr / spacing).ceil() as usize).max(1);
                    for i in 0..m {
                        let a = std::f64::consts::TAU * i as f64 / m as f64;
                        for z in [-1.0, 1.0] {
                            c.points
                                .push(DVec3::new(rr * a.cos(), rr * a.sin(), 0.5 * h * z));
                            c.normals.push(DVec3::Z * z);
                        }
                    }
                }
                c
            }
            Kind::Sphere => {
                let r = 0.5 * self.size.x;
                let n = ((4.0 * std::f64::consts::PI * r * r / (spacing * spacing)).ceil()
                    as usize)
                    .max(60);
                let golden = std::f64::consts::PI * (3.0 - 5f64.sqrt());
                let mut c = PointCloud::default();
                for i in 0..n {
                    let z = 1.0 - 2.0 * (i as f64 + 0.5) / n as f64;
                    let rho = (1.0 - z * z).sqrt();
                    let a = golden * i as f64;
                    let d = DVec3::new(rho * a.cos(), rho * a.sin(), z);
                    c.points.push(d * r);
                    c.normals.push(d);
                }
                c
            }
        };
        let f = self.frame();
        for p in &mut local.points {
            *p = f.transform_point3(*p);
        }
        for n in &mut local.normals {
            *n = f.transform_vector3(*n);
        }
        local
    }

    /// Whether the hand fits the grasp: no surface point lies deeper than
    /// the fingers towards the palm, and the grasp is above the table by
    /// the fingers' width.
    fn hand_clears(&self, cloud: &PointCloud, g: &robot_manipulation::GraspCandidate) -> bool {
        let back = -g.approach_axis.normalize();
        let deepest = cloud
            .points
            .iter()
            .map(|p| (*p - g.center_m).dot(back))
            .fold(f64::NEG_INFINITY, f64::max);
        let floor = self.centre.z - 0.5 * self.size.z;
        deepest <= FINGER_DEPTH_M && g.center_m.z - floor >= MIN_GRASP_Z_M
    }
}

// ---------------------------------------------------------- active grasping

/// The active-grasping scene: a bar on the table whose pose the camera has
/// only roughly and whose heavy end is hidden.
struct Active {
    belief: ObjectBelief,
    truth: ObjectState,
    object: BarObject,
    gripper: ParallelGripper,
    rng: SplitMix64,
    probes: usize,
    failed: usize,
    lifted: bool,
    seed: u64,
}

const HOVER_M: f64 = 0.06;
const TORQUE_NOISE_NM: f64 = 0.02;

fn normal(rng: &mut SplitMix64) -> f64 {
    let u = rng.next_f64().max(1e-300);
    (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * rng.next_f64()).cos()
}

impl Active {
    fn new(seed: u64) -> Self {
        let object = BarObject {
            size_m: DVec3::new(0.04, 0.24, 0.08),
            base_z_m: 0.0,
            mass_kg: 0.6,
        };
        let gripper = ParallelGripper {
            opening_m: OPEN_M,
            ..ParallelGripper::default()
        };
        let estimate = ObjectState {
            x_m: 0.5,
            y_m: 0.0,
            yaw_rad: 0.0,
            com_m: 0.0,
        };
        let sigma = ObjectState {
            x_m: 0.02,
            y_m: 0.015,
            yaw_rad: 0.12,
            com_m: 0.05,
        };
        let mut rng = SplitMix64::new(seed.wrapping_mul(0x9e37_79b9).wrapping_add(11));
        let truth = ObjectState {
            x_m: estimate.x_m + sigma.x_m * normal(&mut rng),
            y_m: estimate.y_m + sigma.y_m * normal(&mut rng),
            yaw_rad: sigma.yaw_rad * normal(&mut rng),
            com_m: (sigma.com_m * normal(&mut rng)).clamp(-0.1, 0.1),
        };
        Self {
            belief: ObjectBelief::gaussian(object, gripper, estimate, sigma, 300, seed),
            truth,
            object,
            gripper,
            rng,
            probes: 0,
            failed: 0,
            lifted: false,
            seed,
        }
    }

    fn state(&self) -> Value {
        let b = &self.belief;
        let n = b.particles().len() as f64;
        let particles: Vec<[f64; 4]> = b
            .particles()
            .iter()
            .zip(b.weights())
            .filter(|(_, w)| **w * n > 0.2)
            .take(200)
            .map(|(p, _)| [p.x_m, p.y_m, p.yaw_rad, p.com_m])
            .collect();
        let (g, p) = b.best_grasp(0.005);
        let m = b.mean();
        let sd = b.std_dev();
        json!({
            "object": { "size": self.object.size_m.to_array(), "base_z": self.object.base_z_m },
            "particles": particles,
            "mean": [m.x_m, m.y_m, m.yaw_rad, m.com_m],
            "std": [sd.x_m, sd.y_m, sd.yaw_rad, sd.com_m],
            "spread_m": b.position_spread_m(),
            "best": { "grasp": g, "p": p },
            "truth": [self.truth.x_m, self.truth.y_m, self.truth.yaw_rad, self.truth.com_m],
            "probes": self.probes,
            "failed": self.failed,
            "lifted": self.lifted,
        })
    }

    fn choose(&self) -> Value {
        let c = self.belief.choose_action(&ActivePolicy {
            seed: self.seed + self.probes as u64,
            ..ActivePolicy::default()
        });
        json!({
            "action": c.action,
            "p_now": c.grasp_probability,
            "p_after": c.expected_probability,
        })
    }

    fn bar_pose(&self, s: &ObjectState, lift_m: f64) -> [f64; 7] {
        let c = s.centre(self.object.centre_z_m() + lift_m);
        pose7(&DAffine3::from_rotation_translation(
            DQuat::from_rotation_z(s.yaw_rad),
            c,
        ))
    }

    /// Carries out `action` on the hidden bar: what the gripper feels, the
    /// belief update, and the motion that shows it.
    fn act(&mut self, action: ManipAction, q0: &[f64]) -> Res<Value> {
        if self.lifted {
            return Err("the bar is already lifted; reset for a new one".into());
        }
        let arm = arm();
        let top = self.object.top_z_m();
        let hover = top + HOVER_M;
        let mut reading = action_reading(&self.object, &self.gripper, &self.truth, &action);
        let mut segs: Vec<Segment> = Vec::new();
        let (x, y, yaw, closed) = match action {
            ManipAction::Touch { x_m, y_m } => (x_m, y_m, self.belief.mean().yaw_rad, true),
            ManipAction::Heft(g) | ManipAction::Grasp(g) => (g.x_m, g.y_m, g.yaw_rad, false),
        };
        let open = if closed { 0.0 } else { OPEN_M };
        let bar_now = self.bar_pose(&self.truth, 0.0);
        let still = |n: usize| Some(vec![bar_now; n]);
        // to hover over the point
        let from = arm.end_effector(q0);
        let hover_pose = top_down(DVec3::new(x, y, hover), yaw);
        let mut q = if from.translation.z > hover + 0.05 {
            let goal = ik(&arm, hover_pose, q0)?;
            let leg = lerp_q(q0, &goal, 1.2);
            segs.push(Segment {
                label: "move over the bar".into(),
                object: still(leg.len()),
                q: leg,
                opening: [open, open],
            });
            goal
        } else {
            let d = from
                .translation
                .truncate()
                .distance(DVec3::new(x, y, 0.0).truncate());
            let leg = tool_line(&arm, q0, hover_pose, 0.4 + 2.5 * d)?;
            let end = leg.last().cloned().unwrap_or(q0.to_vec());
            segs.push(Segment {
                label: "move".into(),
                object: still(leg.len()),
                q: leg,
                opening: [open, open],
            });
            end
        };
        let down = |q: &mut Vec<f64>,
                    z: f64,
                    label: &str,
                    secs: f64,
                    segs: &mut Vec<Segment>,
                    open: f64|
         -> Res<()> {
            let leg = tool_line(&arm, q, top_down(DVec3::new(x, y, z), yaw), secs)?;
            *q = leg.last().cloned().unwrap_or(q.clone());
            segs.push(Segment {
                label: label.into(),
                object: still(leg.len()),
                q: leg,
                opening: [open, open],
            });
            Ok(())
        };
        let zc = top - 0.03;
        let mut contacts: Vec<[f64; 4]> = Vec::new();
        match (action, reading) {
            (ManipAction::Touch { .. }, Reading::Touched(over)) => {
                self.probes += 1;
                let z = if over { top } else { top - 0.035 };
                down(
                    &mut q,
                    z,
                    if over {
                        "touch: contact"
                    } else {
                        "touch: nothing there"
                    },
                    0.6,
                    &mut segs,
                    0.0,
                )?;
                contacts.push([
                    x,
                    y,
                    if over { top } else { 0.0 },
                    f64::from(u8::from(over)),
                ]);
                down(&mut q, hover, "back up", 0.4, &mut segs, 0.0)?;
            }
            (ManipAction::Heft(g) | ManipAction::Grasp(g), Reading::Grasped(outcome)) => {
                let heft = matches!(action, ManipAction::Heft(_));
                if heft {
                    self.probes += 1;
                }
                let tips = g.fingertips(&self.gripper, 0.0);
                match outcome {
                    GraspOutcome::LandsOnTop(i) => {
                        down(
                            &mut q,
                            top,
                            "a finger lands on the top face",
                            0.6,
                            &mut segs,
                            OPEN_M,
                        )?;
                        contacts.push([tips[i].x, tips[i].y, top, 1.0]);
                        if !heft {
                            self.failed += 1;
                        }
                        down(&mut q, hover, "back up", 0.4, &mut segs, OPEN_M)?;
                    }
                    GraspOutcome::Misses => {
                        down(&mut q, zc, "down", 0.6, &mut segs, OPEN_M)?;
                        segs.push(Segment {
                            label: "the jaws close on air".into(),
                            q: vec![q.clone(); 12],
                            opening: [OPEN_M, 0.0],
                            object: still(12),
                        });
                        if !heft {
                            self.failed += 1;
                        }
                        for t in tips {
                            contacts.push([t.x, t.y, 0.0, 0.0]);
                        }
                        down(&mut q, hover, "back up", 0.4, &mut segs, 0.0)?;
                    }
                    GraspOutcome::Slips { torque_nm } | GraspOutcome::Holds { torque_nm } => {
                        down(&mut q, zc, "down", 0.6, &mut segs, OPEN_M)?;
                        // the jaws square the bar up
                        let (s0, s1) = (self.truth, aligned_by_jaws(&self.truth, &g));
                        let close: Vec<[f64; 7]> = (1..=12)
                            .map(|i| {
                                let k = i as f64 / 12.0;
                                let s = ObjectState {
                                    x_m: s0.x_m + (s1.x_m - s0.x_m) * k,
                                    y_m: s0.y_m + (s1.y_m - s0.y_m) * k,
                                    yaw_rad: s0.yaw_rad + (s1.yaw_rad - s0.yaw_rad) * k,
                                    com_m: s1.com_m,
                                };
                                self.bar_pose(&s, 0.0)
                            })
                            .collect();
                        segs.push(Segment {
                            label: "the jaws close and square the bar up".into(),
                            q: vec![q.clone(); 12],
                            opening: [OPEN_M, self.object.size_m.x],
                            object: Some(close),
                        });
                        self.truth = s1;
                        let measured =
                            torque_nm + TORQUE_NOISE_NM * (2.0 * self.rng.next_f64() - 1.0);
                        reading = Reading::Grasped(match outcome {
                            GraspOutcome::Holds { .. } => GraspOutcome::Holds {
                                torque_nm: measured,
                            },
                            _ => GraspOutcome::Slips {
                                torque_nm: measured,
                            },
                        });
                        let w = self.object.size_m.x;
                        let holds = outcome.holds();
                        let rise = if heft { 0.02 } else { 0.15 };
                        let leg = tool_line(
                            &arm,
                            &q,
                            top_down(DVec3::new(x, y, zc + rise), yaw),
                            if heft { 0.5 } else { 1.0 },
                        )?;
                        let n = leg.len();
                        let truth = self.truth;
                        let bar: Vec<[f64; 7]> = (1..=n)
                            .map(|i| {
                                let lift = if holds {
                                    rise * i as f64 / n as f64
                                } else {
                                    0.0
                                };
                                self.bar_pose(&truth, lift)
                            })
                            .collect();
                        q = leg.last().cloned().unwrap_or(q);
                        segs.push(Segment {
                            label: format!(
                                "{} · wrist torque {measured:.2} N·m{}",
                                if heft { "heft" } else { "lift" },
                                if holds {
                                    ""
                                } else {
                                    " · it slips: the heavy end stays down"
                                }
                            ),
                            q: leg,
                            opening: [w, w],
                            object: Some(bar),
                        });
                        if holds && !heft {
                            self.lifted = true;
                        } else {
                            if !heft {
                                self.failed += 1;
                            }
                            let back =
                                tool_line(&arm, &q, top_down(DVec3::new(x, y, zc), yaw), 0.5)?;
                            let n = back.len();
                            let bar: Vec<[f64; 7]> = (1..=n)
                                .map(|i| {
                                    let lift = if holds {
                                        rise * (1.0 - i as f64 / n as f64)
                                    } else {
                                        0.0
                                    };
                                    self.bar_pose(&truth, lift)
                                })
                                .collect();
                            q = back.last().cloned().unwrap_or(q);
                            segs.push(Segment {
                                label: "set it down".into(),
                                q: back,
                                opening: [w, w],
                                object: Some(bar),
                            });
                            let rest = self.bar_pose(&truth, 0.0);
                            segs.push(Segment {
                                label: "open".into(),
                                q: vec![q.clone(); 9],
                                opening: [w, OPEN_M],
                                object: Some(vec![rest; 9]),
                            });
                            let up =
                                tool_line(&arm, &q, top_down(DVec3::new(x, y, hover), yaw), 0.4)?;
                            q = up.last().cloned().unwrap_or(q);
                            segs.push(Segment {
                                label: "back up".into(),
                                object: Some(vec![rest; up.len()]),
                                q: up,
                                opening: [OPEN_M, OPEN_M],
                            });
                        }
                    }
                }
            }
            _ => return Err("reading does not match the action".into()),
        }
        let policy = ActivePolicy::default();
        self.belief.observe_action(
            &action,
            &reading,
            policy.touch_sigma_m,
            policy.torque_sigma_nm,
        );
        Ok(json!({
            "reading": reading,
            "segments": segments_json(&cell_paced(&arm, q0, segs)),
            "contacts": contacts,
            "q": q,
            "state": self.state(),
        }))
    }
}

fn with_active(f: impl FnOnce(&mut Active) -> Res<Value>) -> Res<Value> {
    ACTIVE.with(|a| {
        let mut a = a.borrow_mut();
        let a = a.get_or_insert_with(|| Active::new(1));
        f(a)
    })
}

fn active_reset(req: &Value) -> Res<Value> {
    let seed = req["seed"].as_u64().unwrap_or(1);
    ACTIVE.with(|a| *a.borrow_mut() = Some(Active::new(seed)));
    with_active(|a| Ok(a.state()))
}

fn active_do(req: &Value) -> Res<Value> {
    let action: ManipAction =
        serde_json::from_value(req["action"].clone()).map_err(|e| e.to_string())?;
    let arm = arm();
    let q = joints(&req["q"], &arm)?;
    with_active(|a| a.act(action, &q))
}

// ---------------------------------------------------------------- cloth

/// Spacing of every cloth's particles (m), and where cloth is laid (m).
const CLOTH_SPACING_M: f64 = 0.0125;
const CLOTH_CENTRE: [f64; 2] = [0.5, 0.0];

/// A cloth to put on the table.
struct Material {
    name: &'static str,
    /// Particles along x and y.
    n: [usize; 2],
    /// The mass the bending was tuned at (kg): how it drapes.
    mass_kg: f64,
    /// What the fabric really weighs (g/m², typical): the cloth is given
    /// that mass, draping as at `mass_kg` ([`Cloth::set_mass_keeping_drape`]),
    /// so the air slows it as much as the real one.
    fabric_g_m2: f64,
    /// Compliance of the bending links, `Cloth::set_bending`.
    bending: f64,
    /// Compliance of the curvature constraints, `Cloth::set_stiffness`.
    stiffness: Option<f64>,
    /// Whether bends set (plastic), or spring back.
    sets: bool,
    blurb: &'static str,
}

const MATERIALS: [Material; 5] = [
    Material {
        name: "towel",
        fabric_g_m2: 400.0,
        n: [25, 25],
        mass_kg: 0.08,
        bending: 0.5,
        stiffness: None,
        sets: true,
        blurb: "30 × 30 cm cotton towel: limp, folds stay folded",
    },
    Material {
        name: "napkin",
        fabric_g_m2: 200.0,
        n: [17, 17],
        mass_kg: 0.02,
        bending: 1.0,
        stiffness: None,
        sets: true,
        blurb: "20 × 20 cm napkin: light and limper",
    },
    Material {
        name: "scarf",
        fabric_g_m2: 150.0,
        n: [9, 49],
        mass_kg: 0.05,
        bending: 1.0,
        stiffness: None,
        sets: true,
        blurb: "10 × 60 cm scarf: long and limp",
    },
    Material {
        name: "felt",
        fabric_g_m2: 900.0,
        n: [25, 25],
        mass_kg: 0.12,
        bending: 2e-2,
        stiffness: Some(3e-3),
        sets: false,
        blurb: "30 × 30 cm felt sheet: stiff, springs back open",
    },
    Material {
        name: "ribbon",
        fabric_g_m2: 100.0,
        n: [2, 33],
        mass_kg: 0.01,
        bending: 0.5,
        stiffness: None,
        sets: true,
        blurb: "40 cm ribbon",
    },
];
/// Fingertips closing within this of a particle pinch it (m).
const PINCH_RADIUS_M: f64 = 0.025;
/// Cloth time step (s); a page frame runs as many as fit, at most four.
const CLOTH_DT: f64 = 1.0 / 60.0;
/// Jaw opening (m) for pinching cloth.
const PINCH_OPEN_M: f64 = 0.03;

/// The towel on the table, stepped by the page every frame.
struct ClothSim {
    cloth: Cloth,
    /// Particle positions as f32 x, y, z for the page to read.
    buf: Vec<f32>,
    /// Seconds of simulation owed to the page.
    owed: f64,
    /// Whether the towel has come to rest.
    rest: Rest,
    /// Spreading moves offered by `cloth_spread`, and their simulated
    /// coverage once `cloth_rollout` has tried them.
    moves: Vec<(ClothMove, Option<f64>)>,
    /// A two-handed move to play, from `cloth_two`.
    script: Option<Scripted>,
    /// Two-armed plans worked out by `cloth_two_plan`, for `cloth_two`,
    /// and the towel as they found it (the page simulates on meanwhile).
    two: Vec<TwoArmPlan>,
    two_from: Option<Cloth>,
    /// The takes worked out from `two_from` so far.
    two_takes: Takes,
}

/// A two-handed move being played on the towel: from the towel as it was
/// planned on, frame by frame, so it does what the plan simulated.
struct Scripted {
    script: TwoHandScript,
    start: Cloth,
    /// Next frame to step; `None` before the first.
    frame: Option<usize>,
}

impl ClothSim {
    fn new() -> Self {
        Self::of(&MATERIALS[0])
    }

    fn of(m: &Material) -> Self {
        let mut cloth = Cloth::new(
            m.n[0],
            m.n[1],
            CLOTH_SPACING_M,
            DVec3::new(CLOTH_CENTRE[0], CLOTH_CENTRE[1], 0.0),
            0.0,
            m.mass_kg,
        );
        cloth.set_bending(m.bending);
        cloth.set_stiffness(m.stiffness);
        let area =
            (m.n[0] - 1) as f64 * (m.n[1] - 1).max(1) as f64 * CLOTH_SPACING_M * CLOTH_SPACING_M;
        cloth.set_mass_keeping_drape(m.fabric_g_m2 * 1e-3 * area);
        cloth.air_density = AIR_DENSITY;
        if !m.sets {
            cloth.bend_set_s = f64::INFINITY;
        }
        let mut sim = Self {
            buf: Vec::new(),
            cloth,
            owed: 0.0,
            rest: Rest::default(),
            moves: Vec::new(),
            script: None,
            two: Vec::new(),
            two_from: None,
            two_takes: Default::default(),
        };
        sim.copy_out();
        sim
    }

    fn copy_out(&mut self) {
        self.buf.clear();
        for p in self.cloth.positions() {
            self.buf.extend([p.x as f32, p.y as f32, p.z as f32]);
        }
    }

    /// Fingertips at `tip`, closed or not, `dt` seconds on.
    fn step(&mut self, tip: DVec3, closing: DVec3, closed: bool, dt: f64) -> i32 {
        match (closed, self.cloth.pinched()) {
            (true, None) => {
                if self.cloth.grasp_between(0, tip, closing).is_some() {
                    self.rest.wake(&self.cloth);
                }
            }
            (false, Some(_)) => {
                self.cloth.release();
                self.rest.wake(&self.cloth);
            }
            _ => {}
        }
        self.owed = (self.owed + dt.clamp(0.0, 0.25)).min(4.0 * CLOTH_DT);
        while self.owed >= CLOTH_DT {
            self.owed -= CLOTH_DT;
            // a towel at rest stays at rest: skip it
            if self.cloth.pinched().is_none() && self.rest.asleep {
                continue;
            }
            self.cloth.step(CLOTH_DT, tip);
            self.rest.stepped(&self.cloth);
        }
        self.copy_out();
        self.cloth.pinched().map_or(-1, |i| i as i32)
    }

    /// Plays the two-handed move on to (not past) script frame `to`, at
    /// most 30 frames a call; the frames left, or -1 when there is none.
    fn script_to(&mut self, to: usize) -> i32 {
        let Some(sc) = self.script.as_mut() else {
            return -1;
        };
        let mut f = match sc.frame {
            Some(f) => f,
            None => {
                self.cloth = sc.start.clone();
                0
            }
        };
        let end = sc.script.tips.len().min(to.saturating_add(1)).min(f + 30);
        while f < end {
            sc.script.step(&mut self.cloth, f);
            f += 1;
        }
        sc.frame = Some(f);
        let left = sc.script.tips.len() - f;
        if left == 0 {
            self.script = None;
        }
        self.rest.wake(&self.cloth);
        self.copy_out();
        left as i32
    }

    fn state(&self) -> Value {
        let c = &self.cloth;
        json!({
            "coverage": c.coverage(),
            "max_stretch": c.max_stretch(),
            "mean_speed": c.mean_speed(),
            "settled": self.rest.asleep,
            "pinched": c.pinched(),
        })
    }

    /// The top of the cloth at `xy`, or the table: where a pinch there
    /// closes, and where something laid there lands.
    fn surface(&self, xy: DVec3, radius: f64) -> f64 {
        let c = &self.cloth;
        c.positions()
            .iter()
            .filter(|p| (**p - xy).truncate().length() < radius)
            .map(|p| p.z)
            .fold(0.5 * c.thickness_m, f64::max)
    }
}

fn cloth_reset(req: &Value) -> Res<Value> {
    let name = req["material"].as_str().unwrap_or("towel");
    let m = MATERIALS
        .iter()
        .find(|m| m.name == name)
        .ok_or_else(|| format!("unknown material {name:?}"))?;
    CLOTH.with(|c| {
        let mut c = c.borrow_mut();
        *c = ClothSim::of(m);
        let t = &c.cloth;
        Ok(json!({
            "material": m.name,
            "blurb": m.blurb,
            "nx": t.nx(),
            "ny": t.ny(),
            "spacing": t.spacing(),
            "thickness": t.thickness_m,
            "triangles": t.triangles().concat(),
        }))
    })
}

/// Raw per-frame step: fingertips at `(x, y, z)`, the jaws closing along
/// `(cx, cy, cz)`, `closed` non-zero when they are shut, `dt` seconds of
/// page time. Returns the pinched particle or -1; the positions are then
/// at [`cloth_ptr`].
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn cloth_step(
    x: f64,
    y: f64,
    z: f64,
    cx: f64,
    cy: f64,
    cz: f64,
    closed: i32,
    dt: f64,
) -> i32 {
    CLOTH.with(|c| {
        c.borrow_mut()
            .step(DVec3::new(x, y, z), DVec3::new(cx, cy, cz), closed != 0, dt)
    })
}

/// Raw step while a two-handed move plays: on to script frame `to` (the
/// page's playback sample `j` is frame `2j + 1`), at most 30 frames a
/// call. Returns the script frames left (0 once done), or -1 with none.
#[no_mangle]
pub extern "C" fn cloth_script_to(to: i32) -> i32 {
    let to = usize::try_from(to).unwrap_or(0);
    CLOTH.with(|c| c.borrow_mut().script_to(to))
}

/// The particle positions (f32 x, y, z) after the last [`cloth_step`].
#[no_mangle]
pub extern "C" fn cloth_ptr() -> *const f32 {
    CLOTH.with(|c| c.borrow().buf.as_ptr())
}

/// Number of floats at [`cloth_ptr`].
#[no_mangle]
pub extern "C" fn cloth_len() -> usize {
    CLOTH.with(|c| c.borrow().buf.len())
}

/// The arm's reach over the table for laying cloth (m).
fn reachable(p: DVec3) -> bool {
    (0.3..0.75).contains(&p.x) && p.y.abs() < 0.35
}

/// Where both arms can lay cloth, holding it level from either side: off
/// the first arm's base by 38 cm, where it can still turn its hand.
fn reachable_by_both(p: DVec3) -> bool {
    reachable(p) && p.x >= 0.38
}

/// Offers the spreading moves to try (`Cloth::spread_candidates`); the
/// page then tries each with `cloth_rollout`.
fn cloth_spread() -> Value {
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        let moves = sim.cloth.spread_candidates(reachable);
        sim.moves = moves.iter().map(|m| (*m, None)).collect();
        json!({
            "coverage": sim.cloth.coverage(),
            "moves": moves.iter().map(|m| json!({
                "pick": m.pick.to_array(),
                "place": m.place.to_array(),
            })).collect::<Vec<_>>(),
        })
    })
}

/// Simulates spreading move `index` on a copy of the towel: the coverage
/// it would leave.
fn cloth_rollout(req: &Value) -> Res<Value> {
    let i = req["index"].as_u64().ok_or("expected a move index")? as usize;
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        let m = sim.moves.get(i).ok_or("no such move")?.0;
        let coverage = match spread_carry(&arm(), &m) {
            Ok(j) => sim.cloth.rollout_along(&m, &carry_tips(&arm(), &j)),
            // the arm cannot carry it: as the library would
            Err(_) => sim.cloth.rollout(&m),
        }
        .coverage();
        sim.moves[i].1 = Some(coverage);
        Ok(json!({ "coverage": coverage }))
    })
}

/// The joints that pinch `mv`'s pick point (the first) and carry it over
/// [`ClothMove::arc`] at a real cell's pace ([`cell_paced`]), every [`DT`]:
/// what the arm will do, and what the look-ahead simulates.
fn spread_carry(arm: &SerialChain, mv: &ClothMove) -> Res<Vec<Vec<f64>>> {
    let yaw = pinch_yaw(mv.pick, mv.place);
    let q_pick = ik(arm, top_down(mv.pick, yaw), &HOME)?;
    let poses = mv.arc(1.0 / DT).into_iter().map(|p| top_down(p, yaw));
    let carry = tool_path(arm, &q_pick, poses)?;
    let paced = cell_paced(
        arm,
        &q_pick,
        vec![Segment {
            label: String::new(),
            q: carry,
            opening: [0.0, 0.0],
            object: None,
        }],
    );
    Ok(std::iter::once(q_pick)
        .chain(paced.into_iter().flat_map(|s| s.q))
        .collect())
}

/// The fingertips along `joints` ([`spread_carry`], every [`DT`] from the
/// first) at [`ROLLOUT_FPS`] points a second, after the first.
fn carry_tips(arm: &SerialChain, joints: &[Vec<f64>]) -> Vec<DVec3> {
    let times: Vec<f64> = (0..joints.len()).map(|i| i as f64 * DT).collect();
    let end = times.last().copied().unwrap_or(0.0);
    let n = (end * ROLLOUT_FPS).round().max(1.0) as usize;
    (1..=n)
        .map(|j| {
            let t = (j as f64 / ROLLOUT_FPS).min(end);
            arm.end_effector(&joints_at(joints, &times, t)).translation
        })
        .collect()
}

/// Jaws across the direction of travel, turned into (-90°, 90°].
fn pinch_yaw(from: DVec3, to: DVec3) -> f64 {
    let d = to - from;
    if d.truncate().length() < 1e-6 {
        return 0.0;
    }
    let mut yaw = d.y.atan2(d.x) + std::f64::consts::FRAC_PI_2;
    while yaw > std::f64::consts::FRAC_PI_2 {
        yaw -= std::f64::consts::PI;
    }
    while yaw <= -std::f64::consts::FRAC_PI_2 {
        yaw += std::f64::consts::PI;
    }
    yaw
}

/// Plans one cloth manipulation: pinch at a point, carry it over an arc
/// and lay it at another (a fold), or lift it and let go (a crumple).
fn cloth_plan(req: &Value) -> Res<Value> {
    let arm = arm();
    let q = joints(&req["q"], &arm)?;
    let kind = req["kind"].as_str().unwrap_or("custom");
    CLOTH.with(|c| {
        let sim = c.borrow();
        let cl = &sim.cloth;
        let at = |i: usize, j: usize| cl.positions()[cl.index(i, j)];
        let (nx, ny) = (cl.nx() - 1, cl.ny() - 1);
        let (mx, my) = (nx / 2, ny / 2);
        let xy = |v: &Value| -> Res<DVec3> {
            let f = floats(v)?;
            if f.len() < 2 {
                return Err("expected [x, y]".into());
            }
            Ok(DVec3::new(f[0], f[1], 0.0))
        };
        let centroid = cl.positions().iter().copied().sum::<DVec3>() / cl.positions().len() as f64;
        let (pick, place, label) = if kind == "spread" {
            let i = req["index"].as_u64().ok_or("expected a move index")? as usize;
            let (m, _) = sim
                .moves
                .get(i)
                .ok_or("no such move: ask cloth_spread first")?;
            (m.pick, Some(m.place), "spread it out")
        } else {
            let (pick, place, label) = match kind {
                "diagonal" => (at(0, 0), Some(at(nx, ny)), "fold corner to corner"),
                "corner" => (at(0, 0), Some(centroid), "fold a corner to the middle"),
                // across the longer side
                "half" if ny >= nx => (at(mx, 0), Some(at(mx, ny)), "fold in half"),
                "half" => (at(0, my), Some(at(nx, my)), "fold in half"),
                "crumple" => (at(mx, my), None, "lift by the middle and drop"),
                "custom" => (xy(&req["pick"])?, Some(xy(&req["place"])?), "fold"),
                other => return Err(format!("unknown cloth action {other:?}")),
            };
            // pinch the top layer where asked
            let top = DVec3::new(pick.x, pick.y, sim.surface(pick, 0.012));
            let particle = cl
                .pinchable(top, PINCH_RADIUS_M)
                .ok_or("there is no cloth there to pinch")?;
            let pick = cl.positions()[particle] + DVec3::Z * 0.002;
            let place = place.map(|p| {
                let p = DVec3::new(p.x, p.y, 0.0);
                // land on whatever is there, a layer up
                DVec3::new(p.x, p.y, sim.surface(p, 0.012) + cl.thickness_m + 0.002)
            });
            (pick, place, label)
        };
        let yaw = pinch_yaw(pick, place.unwrap_or(pick + DVec3::X));
        let hover = pick + DVec3::Z * 0.12;
        // the pinch and the carry: for a fold or a spread, as the
        // look-ahead simulates it ([`spread_carry`])
        let (q_pick, carry) = match place {
            Some(place) => {
                let mv = if kind == "spread" {
                    sim.moves[req["index"].as_u64().unwrap_or(0) as usize].0
                } else {
                    ClothMove::pull(0, pick, place)
                };
                let mut j = spread_carry(&arm, &mv)?;
                let carry = j.split_off(1);
                (j.remove(0), carry)
            }
            None => {
                let q_pick = ik(&arm, top_down(pick, yaw), &HOME)?;
                let up = tool_line(&arm, &q_pick, top_down(pick + DVec3::Z * 0.35, yaw), 1.6)?;
                let lift = cell_paced(
                    &arm,
                    &q_pick,
                    vec![Segment {
                        label: String::new(),
                        q: up,
                        opening: [0.0, 0.0],
                        object: None,
                    }],
                );
                (q_pick, lift.into_iter().flat_map(|s| s.q).collect())
            }
        };
        let q_hover = ik(&arm, top_down(hover, yaw), &q_pick)?;
        let d = dist(&q, &q_hover);
        let mut segs = cell_paced(
            &arm,
            &q,
            vec![
                Segment {
                    label: "move above the pinch point".into(),
                    q: lerp_q(&q, &q_hover, (d / 1.2).max(0.8)),
                    opening: [OPEN_M, PINCH_OPEN_M],
                    object: None,
                },
                Segment {
                    label: "lower the fingertips to the cloth".into(),
                    q: lerp_q(&q_hover, &q_pick, 0.8),
                    opening: [PINCH_OPEN_M, PINCH_OPEN_M],
                    object: None,
                },
                Segment {
                    label: "pinch".into(),
                    q: vec![q_pick.clone(); (0.4 / DT) as usize],
                    opening: [PINCH_OPEN_M, 0.0],
                    object: None,
                },
            ],
        );
        let q_end = carry.last().cloned().unwrap_or(q_pick.clone());
        segs.push(Segment {
            label: if place.is_some() {
                "lift and carry it over".into()
            } else {
                "lift it".into()
            },
            q: carry,
            opening: [0.0, 0.0],
            object: None,
        });
        let end = arm.end_effector(&q_end).translation;
        let up = DVec3::new(end.x, end.y, end.z.max(0.12) + 0.08);
        let rise = tool_line(&arm, &q_end, top_down(up, yaw), 0.7)?;
        segs.extend(cell_paced(
            &arm,
            &q_end,
            vec![
                Segment {
                    label: if place.is_some() {
                        "let go".into()
                    } else {
                        "let it drop".into()
                    },
                    q: vec![q_end.clone(); (0.3 / DT) as usize],
                    opening: [0.0, PINCH_OPEN_M],
                    object: None,
                },
                Segment {
                    label: "move away".into(),
                    q: rise,
                    opening: [PINCH_OPEN_M, OPEN_M],
                    object: None,
                },
            ],
        ));
        Ok(json!({
            "label": label,
            "pick": pick.to_array(),
            "place": place.map(|p| p.to_array()),
            "segments": segments_json(&segs),
        }))
    })
}

/// Eased 0 to 1.
fn ease(s: f64) -> f64 {
    0.5 - 0.5 * (std::f64::consts::PI * s.clamp(0.0, 1.0)).cos()
}

/// A fingertip pose for the two-armed moves: tipped `tilt` from pointing
/// down toward `toward` (+1: +x, the first arm; -1: -x, the second), the
/// jaws closing in the x-z plane (the hand narrow along y).
fn hand_pose(p: DVec3, toward: f64, tilt: f64) -> DAffine3 {
    let z = DVec3::new(toward * tilt.sin(), 0.0, -tilt.cos());
    let x = z.cross(DVec3::Y) * toward;
    DAffine3 {
        matrix3: DMat3::from_cols(x, z.cross(x), z),
        translation: p,
    }
}

/// The tilt a hand wants with its fingertips at `z`, `out` from its own
/// base (horizontally): pointing down near the table, tipping over above
/// 8 cm to point level at 22 cm and up, so each arm stays on its own side
/// of what the two hold up; but pointing down within 35 cm of its base,
/// where the wrist has no room to point level (level from 50 cm out).
fn wanted_tilt(z: f64, out: f64) -> f64 {
    let s = ((z - 0.08) / 0.14).clamp(0.0, 1.0) * ((out - 0.35) / 0.15).clamp(0.0, 1.0);
    std::f64::consts::FRAC_PI_2 * s * s * (3.0 - 2.0 * s)
}

/// How far (rad) a sample of [`track`] turns the hand toward a quarter
/// turn from [`hand_pose`], where two hands come closest without
/// touching, when [`TURN_HANDS`] is on (tried: toward no turn they
/// touched more).
const SPIN_PULL: f64 = 0.05;

thread_local! {
    /// Whether two-arm catches close the pads on a patch (else they hold
    /// the one particle): off only for probes.
    static AIR_PADS: Cell<bool> = const { Cell::new(true) };
}

thread_local! {
    /// Whether [`track`] turns the hands by [`SPIN_PULL`] a sample: on
    /// for the two-arm plans tried after the plain ones fall short.
    static TURN_HANDS: Cell<bool> = const { Cell::new(false) };
}

/// Joints following `arm`'s fingertips along `tips` from `q`, tilted as
/// [`wanted_tilt`] asks where it can reach (less where it cannot, by at
/// most 6° a sample), the hand free to turn about its own axis (up to 17°
/// a sample: the pinch does not care) to keep the joints moving smoothly.
/// `None` where they cannot follow on without a jump.
fn track(arm: &SerialChain, q: &[f64], tips: &[DVec3], toward: f64) -> Option<Vec<Vec<f64>>> {
    let tstep = 0.1;
    let spins = [0.0, 0.15, -0.15, 0.3, -0.3];
    let jump = 0.3;
    let mut out = Vec::with_capacity(tips.len());
    let mut seed = q.to_vec();
    // start from the hand's tilt and turn as they are
    let now = arm.end_effector(q).matrix3;
    let mut tilt = (toward * now.z_axis.x).atan2(-now.z_axis.z).max(0.0);
    let mut spin = {
        let base = hand_pose(DVec3::ZERO, toward, tilt).matrix3;
        let x = base.transpose() * now.x_axis;
        x.y.atan2(x.x)
    };
    for &tip in tips {
        let reach = (tip - arm.base.translation).truncate().length();
        let want = wanted_tilt(tip.z, reach).clamp(tilt - tstep, tilt + tstep);
        // the tilt wanted, else the nearest to it within a step of now,
        // else any less
        let mut tilts: Vec<f64> = (-4..=4)
            .map(|i| (tilt + f64::from(i) * 0.25 * tstep).clamp(0.0, std::f64::consts::FRAC_PI_2))
            .collect();
        tilts.sort_by(|a, b| (a - want).abs().total_cmp(&(b - want).abs()));
        let lower = (tilt - tstep).max(0.0);
        tilts.extend((1..=16).map(|i| lower * (1.0 - f64::from(i) / 16.0)));
        let mut found = None;
        'tilts: for t in tilts {
            // turning toward the nearest quarter turn, where two hands fit
            let quarter = std::f64::consts::FRAC_PI_2;
            let across =
                ((spin - quarter) / std::f64::consts::PI).round() * std::f64::consts::PI + quarter;
            let pull = if TURN_HANDS.get() {
                (across - spin).clamp(-SPIN_PULL, SPIN_PULL)
            } else {
                0.0
            };
            for ds in std::iter::once(pull).chain(spins) {
                let pose = hand_pose(tip, toward, t) * DAffine3::from_rotation_z(spin + ds);
                if let Ok(r) = arm.solve_pose_ik(pose, &seed, 100) {
                    if r.position_error_m < 2e-3
                        && r.orientation_error_rad < 2e-2
                        && dist(&r.q, &seed) < jump
                    {
                        found = Some((r.q, t, spin + ds));
                        break 'tilts;
                    }
                }
            }
        }
        let (qk, tk, sk) = found?;
        (tilt, spin) = (tk, sk);
        seed = qk.clone();
        out.push(qk);
    }
    Some(out)
}

/// Joint samples putting `arm`'s fingertips at each of `tips` in turn
/// (see [`track`]), starting from `q`. The path is cut where the hand
/// starts or stops holding (`free` is false while it holds); each stretch
/// is followed from where the last ended if it can be, else from a fresh
/// IK solution, the change of posture made in joint space over the free
/// side of the cut: the cloth only feels where a holding hand is.
fn tilted_path(
    arm: &SerialChain,
    q: &[f64],
    tips: &[DVec3],
    free: &[bool],
    toward: f64,
) -> Res<Vec<Vec<f64>>> {
    const BRIDGE: usize = 20;
    // samples an eased change of posture from a to b needs to keep within
    // 70% of the Panda's joint speed and acceleration limits
    let needs = |a: &[f64], b: &[f64]| -> usize {
        let l = cell_limits();
        let t = a
            .iter()
            .zip(b)
            .zip(l.velocity.iter().zip(&l.acceleration))
            .map(|((x, y), (v, acc))| {
                let d = (x - y).abs();
                (std::f64::consts::PI * d / (2.0 * 0.7 * v))
                    .max(std::f64::consts::PI * (d / (2.0 * 0.7 * acc)).sqrt())
            })
            .fold(0.0, f64::max);
        ((t / DT).ceil() as usize).max(BRIDGE)
    };
    let mut out: Vec<Vec<f64>> = Vec::with_capacity(tips.len());
    let mut start = 0;
    while start < tips.len() {
        let end = (start..tips.len())
            .find(|&i| free[i] != free[start])
            .unwrap_or(tips.len());
        let part = &tips[start..end];
        let last = out.last().cloned().unwrap_or_else(|| q.to_vec());
        let mut rng = SplitMix64::new(start as u64 + 1);
        let mut chosen = track(arm, &last, part, toward).map(|p| (p, false));
        for k in 0..16 {
            if chosen.is_some() {
                break;
            }
            let seed: Vec<f64> = if k == 0 {
                HOME.to_vec()
            } else {
                arm.joints
                    .iter()
                    .map(|j| rng.uniform(j.lower, j.upper))
                    .collect()
            };
            for tilt in [wanted_tilt(part[0].z, 1.0), 0.0] {
                let Ok(r) = arm.solve_pose_ik(hand_pose(part[0], toward, tilt), &seed, 300) else {
                    continue;
                };
                if r.position_error_m < 1e-3 && r.orientation_error_rad < 1e-2 {
                    if let Some(p) = track(arm, &r.q, part, toward) {
                        chosen = Some((p, true));
                        break;
                    }
                }
            }
        }
        let (mut path, jumped) = chosen.ok_or_else(|| {
            let p = part[0];
            format!("cannot follow from ({:.2}, {:.2}, {:.2})", p.x, p.y, p.z)
        })?;
        if jumped {
            if free[start] {
                // ease from where it was into the new posture
                let n = needs(&last, &path[0]).min(path.len());
                let to = path[n - 1].clone();
                for (i, qi) in path.iter_mut().take(n).enumerate() {
                    let s = ease((i + 1) as f64 / n as f64);
                    *qi = last.iter().zip(&to).map(|(a, b)| a + (b - a) * s).collect();
                }
            } else {
                // end the free stretch before in the new posture
                let free_before = out.len() - (0..out.len()).rev().take_while(|&i| free[i]).count();
                let n = needs(out.last().map_or(q, |v| v.as_slice()), &path[0])
                    .min(out.len() - free_before);
                let j = out.len() - n;
                let from = if j == 0 {
                    q.to_vec()
                } else {
                    out[j - 1].clone()
                };
                let to = path[0].clone();
                for (i, qi) in out[j..].iter_mut().enumerate() {
                    let s = ease((i + 1) as f64 / (n + 1) as f64);
                    *qi = from.iter().zip(&to).map(|(a, b)| a + (b - a) * s).collect();
                }
            }
        }
        out.append(&mut path);
        start = end;
    }
    Ok(out)
}

/// One way to share the two-handed spread between the arms (passed as
/// JSON from the page's planning workers).
#[derive(serde::Serialize, serde::Deserialize)]
struct TwoArmPlan {
    script: TwoHandScript,
    /// The way it is ([`WAYS`]), and whether its take was simulated afresh
    /// for the turned hands (see [`two_arm_plan`]).
    #[serde(default)]
    way: usize,
    #[serde(default)]
    fresh_take: bool,
    /// Whether [`track`] turned the hands (see [`TURN_HANDS`]).
    turned: bool,
    /// The share of its flat area the cloth covers at the end, once it
    /// has settled on the table.
    settled: f64,
    /// The cloth at the end, settled on the table (for the probes; not
    /// sent to the page).
    #[serde(skip)]
    #[cfg_attr(not(test), allow(dead_code))]
    after: Option<Cloth>,
    /// The cloth laid, the hands about to let go (for the probes).
    #[serde(skip)]
    #[cfg_attr(not(test), allow(dead_code))]
    laid: Option<Cloth>,
    /// The script's hand that each arm is.
    hand: [usize; 2],
    /// The script frame each sample of `paths` ends with.
    frames: Vec<usize>,
    /// Whether each script hand holds, per frame (and one past the end).
    held: Vec<[bool; 2]>,
    /// Each arm's joints turning its hand from where it was.
    turn: [Vec<Vec<f64>>; 2],
    /// Each arm's joints every [`DT`] along the script.
    paths: [Vec<Vec<f64>>; 2],
    /// Each arm's joints on the way back to the ready pose.
    home: [Vec<Vec<f64>>; 2],
    /// Closest the arms come (m), on the way back too.
    gap: f64,
    /// The largest fraction of a joint speed or acceleration limit used.
    limit_use: f64,
    /// How long the take lasted at the planner's own pace (s).
    unpaced_s: f64,
    /// Furthest a caught particle was from its fingertips (m).
    catch_miss: f64,
}

/// Whether each script hand holds at each frame (and one past the end).
fn holding(script: &TwoHandScript) -> Vec<[bool; 2]> {
    let n = script.tips.len();
    let mut held = vec![[false; 2]; n + 1];
    for f in 0..=n {
        if f > 0 {
            held[f] = held[f - 1];
        }
        for (_, e) in script.events.iter().filter(|(g, _)| *g == f) {
            match *e {
                HandEvent::Grasp { hand, .. } => held[f][hand] = true,
                HandEvent::Release { hand } => held[f][hand] = false,
            }
        }
    }
    held
}

/// Script frames per joint sample of a take: the joints are worked out at
/// frames `STEP - 1`, `2 STEP - 1`, ...
const STEP: usize = 2;

/// The share of the Panda's datasheet joint speed and acceleration limits
/// a real cell would run it at (as MoveIt scales a plan's speed and
/// acceleration; its generated configs default to 10%). Everything the two
/// arms do is held within these "cell limits".
const VELOCITY_SCALING: f64 = 0.5;
const ACCELERATION_SCALING: f64 = 0.3;
/// The fastest a fingertip moves (m/s): the reduced speed of ISO 10218-1
/// for a robot working beside people.
const TIP_SPEED: f64 = 0.25;
/// Seconds the Franka Hand takes to close on a pinch or open from one, the
/// arms still meanwhile: [`PINCH_OPEN_M`] at 50 mm/s per finger.
const GRIP_S: f64 = PINCH_OPEN_M / 2.0 / 0.05;

/// The Panda's joint limits as a real cell runs it ([`VELOCITY_SCALING`],
/// [`ACCELERATION_SCALING`]).
fn cell_limits() -> JointRateLimits {
    let mut l = JointRateLimits::panda();
    l.velocity.iter_mut().for_each(|v| *v *= VELOCITY_SCALING);
    l.acceleration
        .iter_mut()
        .for_each(|a| *a *= ACCELERATION_SCALING);
    l
}

/// The share of the cell limits and of [`TIP_SPEED`] one arm's moves are
/// paced to: the rest is room for sampling them at [`DT`].
const ONE_ARM_SHARE: f64 = 0.95;
/// Each sample of a one-arm move is split this many times when it is
/// retimed, so its corners can be eased.
const SPLIT: usize = 1;

/// Seconds the Franka Hand takes to go from opening `a` to `b` (m), each
/// finger at 50 mm/s.
fn grip_secs(a: f64, b: f64) -> f64 {
    (a - b).abs() / 2.0 / 0.05
}

/// `segs`, the moves of one arm from `q0`, at a real cell's pace: the
/// same paths, each move from rest to rest with its joints within
/// [`ONE_ARM_SHARE`] of the cell limits and its fingertips of
/// [`TIP_SPEED`]; the arm still while the gripper opens or closes, for
/// as long as the Franka Hand takes. Moves are only ever slowed.
fn cell_paced(arm: &SerialChain, q0: &[f64], segs: Vec<Segment>) -> Vec<Segment> {
    let mut l = cell_limits();
    l.velocity.iter_mut().for_each(|v| *v *= ONE_ARM_SHARE);
    l.acceleration.iter_mut().for_each(|a| *a *= ONE_ARM_SHARE);
    let fine = DT / SPLIT as f64;
    let mut prev = q0.to_vec();
    let mut out = Vec::with_capacity(segs.len());
    for mut s in segs {
        if s.q.iter().all(|q| dist(q, &prev) < 1e-9) {
            let n = ((grip_secs(s.opening[0], s.opening[1]) / DT).ceil() as usize)
                .max(s.q.len())
                .max(1);
            s.q = vec![prev.clone(); n];
            if let Some(o) = s.object.as_mut() {
                let last = *o.last().unwrap_or(&[0.0; 7]);
                o.resize(n, last);
            }
            out.push(s);
            continue;
        }
        // the path from where the last move ended, each sample split
        let lerp = |a: &[f64], b: &[f64], f: f64| -> Vec<f64> {
            a.iter().zip(b).map(|(x, y)| x + (y - x) * f).collect()
        };
        let mut path = vec![prev.clone()];
        let mut poses: Vec<Vec<f64>> = Vec::new();
        if let Some(o) = &s.object {
            poses.push(o[0].to_vec());
        }
        for (i, q) in s.q.iter().enumerate() {
            let last = path.last().unwrap().clone();
            let last_pose = poses.last().cloned();
            for j in 1..=SPLIT {
                let f = j as f64 / SPLIT as f64;
                path.push(lerp(&last, q, f));
                if let (Some(o), Some(lp)) = (&s.object, &last_pose) {
                    poses.push(lerp(lp, &o[i.min(o.len() - 1)], f));
                }
            }
        }
        let tips: Vec<DVec3> = path
            .iter()
            .map(|q| arm.end_effector(q).translation)
            .collect();
        let at_least: Vec<f64> = tips
            .windows(2)
            .map(|w| w[0].distance(w[1]) / (ONE_ARM_SHARE * TIP_SPEED))
            .collect();
        let t = retime_samples(&[&path], &[&l], fine, &at_least);
        s.q = sample_at(&path, &t, DT);
        if s.object.is_some() {
            s.object = Some(
                sample_at(&poses, &t, DT)
                    .into_iter()
                    .map(|p| {
                        let r = DQuat::from_xyzw(p[3], p[4], p[5], p[6]).normalize();
                        [p[0], p[1], p[2], r.x, r.y, r.z, r.w]
                    })
                    .collect(),
            );
        }
        prev = s.q.last().cloned().unwrap_or(prev);
        out.push(s);
    }
    out
}

/// Fraction of the cell's joint limits a take is planned and paced to:
/// the rest is left for the catching hands' servoing.
const PACE_MARGIN: f64 = 0.6;
/// Seconds over which a catching hand closes in on its particle as the
/// cloth now is, and draws it back onto its path once caught.
const SERVO_S: f64 = 1.0;
/// Fastest the servoing moves a hand off its path (m/s), and speeds it up
/// or slows it down (m/s²), and how briskly it follows (Hz).
const SERVO_SPEED: f64 = 0.3;
const SERVO_ACC: f64 = 0.8;
const SERVO_HZ: f64 = 1.5;
/// Time constant (s) the servoing's joint changes follow the IK with...
const SERVO_SMOOTH_S: f64 = 0.1;
/// ...within this share of each joint's speed and acceleration limits:
/// with the path's [`PACE_MARGIN`], what the joints can do.
const SERVO_SHARE: f64 = 0.25;
/// A hand closes when its particle is within this of its fingertips (m)...
const CATCH_TOL_M: f64 = 0.01;
/// ...waiting for up to this long (s) for it to come within, the arms
/// still on their paths...
const CATCH_WAIT_S: f64 = 2.0;
/// ...and the servoing meanwhile this many times faster (a swinging
/// corner is followed), within this share of the joint limits.
const SERVO_WAIT_BOOST: f64 = 3.0;
const SERVO_WAIT_SHARE: f64 = 0.9;
/// The share of the joint limits the arms are held to as played, path and
/// servoing together.
const OUTPUT_SHARE: f64 = 0.9;

/// Both arms' joints at frames `STEP - 1`, `2 STEP - 1`, ... of `script`,
/// each after its start `q` (see [`tilted_path`]), smoothed ([`smooth`]).
fn take_joints(
    script: &TwoHandScript,
    q: [&[f64]; 2],
    hand: [usize; 2],
) -> Res<[Vec<Vec<f64>>; 2]> {
    let arms = [arm(), arm2()];
    let toward = [1.0, -1.0];
    let n = script.tips.len();
    let held = holding(script);
    let frames: Vec<usize> = (STEP - 1..n).step_by(STEP).collect();
    let mut paths: [Vec<Vec<f64>>; 2] = [Vec::new(), Vec::new()];
    for k in 0..2 {
        let h = hand[k];
        let along: Vec<DVec3> = frames.iter().map(|&f| script.tips[f][h]).collect();
        let free: Vec<bool> = frames
            .iter()
            .map(|&f| !held[f][h] && !held[(f + 1).min(n)][h])
            .collect();
        let raw = tilted_path(&arms[k], q[k], &along, &free, toward[k])
            .map_err(|e| format!("arm {}: {e}", k + 1))?;
        let mut path = smooth(q[k], &raw);
        // where the hand catches or lets go it is exactly where IK put
        // it: the difference spread smoothly over the samples around
        const W: usize = 10;
        for pj in (1..raw.len())
            .filter(|&j| free[j] != free[j - 1])
            .flat_map(|j| [j - 1, j])
        {
            let d: Vec<f64> = raw[pj].iter().zip(&path[pj]).map(|(a, b)| a - b).collect();
            for (i, qi) in path
                .iter_mut()
                .enumerate()
                .take((pj + W + 1).min(raw.len()))
                .skip(pj.saturating_sub(W))
            {
                let w = 1.0 - ease((i as f64 - pj as f64).abs() / W as f64);
                for (x, dx) in qi.iter_mut().zip(&d) {
                    *x += w * dx;
                }
            }
        }
        paths[k] = path;
    }
    Ok(paths)
}

/// `path` (after `from`) smoothed: each sample the Gaussian-weighted mean
/// of its neighbours (σ = 3 samples, mirrored at the ends, which stay
/// put). IK picks each sample on its own and they jitter by milliradians:
/// nothing to the hand, but jolts against the joints' acceleration limits.
fn smooth(from: &[f64], path: &[Vec<f64>]) -> Vec<Vec<f64>> {
    const SIGMA: f64 = 3.0;
    const R: i64 = 9;
    let w: Vec<f64> = (-R..=R)
        .map(|i| (-((i * i) as f64) / (2.0 * SIGMA * SIGMA)).exp())
        .collect();
    let all: Vec<&[f64]> = std::iter::once(from)
        .chain(path.iter().map(Vec::as_slice))
        .collect();
    let n = all.len() as i64;
    (1..n)
        .map(|j| {
            if j == n - 1 {
                return all[j as usize].to_vec();
            }
            let mut acc = vec![0.0; from.len()];
            let mut sum = 0.0;
            for (k, wk) in (-R..=R).zip(&w) {
                let i = j + k;
                let i = if i < 0 {
                    -i
                } else if i >= n {
                    2 * (n - 1) - i
                } else {
                    i
                };
                for (a, x) in acc.iter_mut().zip(all[i.clamp(0, n - 1) as usize]) {
                    *a += wk * x;
                }
                sum += wk;
            }
            acc.iter().map(|a| a / sum).collect()
        })
        .collect()
}

/// When (s) both arms pass each of their samples `paths` (after their
/// first, held from the start) to keep within [`PACE_MARGIN`] of the
/// Panda's joint limits, from rest to rest, and how long each frame of
/// `script` then lasts.
fn take_pace(script: &TwoHandScript, paths: &[Vec<Vec<f64>>; 2]) -> (Vec<f64>, Vec<f64>) {
    let mut l = cell_limits();
    l.velocity.iter_mut().for_each(|v| *v *= PACE_MARGIN);
    l.acceleration.iter_mut().for_each(|a| *a *= PACE_MARGIN);
    let seqs = paths.each_ref().map(|p| with_start(p));
    let m = seqs[0].len();
    // the fingertips within their share of [`TIP_SPEED`]
    let arms = [arm(), arm2()];
    let tips: [Vec<DVec3>; 2] = std::array::from_fn(|k| {
        seqs[k]
            .iter()
            .map(|q| arms[k].end_effector(q).translation)
            .collect()
    });
    let at_least: Vec<f64> = (0..m - 1)
        .map(|i| {
            (0..2)
                .map(|k| tips[k][i].distance(tips[k][i + 1]))
                .fold(0.0, f64::max)
                / (PACE_MARGIN * TIP_SPEED)
        })
        .collect();
    // the arms come to rest where a gripper closes: the catch can then
    // wait on the cloth without a jolt
    let mut cuts: Vec<usize> = script
        .events
        .iter()
        .filter(|(_, e)| matches!(e, HandEvent::Grasp { .. }))
        .map(|&(f, _)| (f as f64 / STEP as f64).round() as usize)
        .filter(|&i| i > 0 && i + 1 < m)
        .collect();
    cuts.sort_unstable();
    cuts.dedup();
    cuts.push(m - 1);
    let mut t = vec![0.0];
    let mut from = 0;
    for &to in &cuts {
        let piece = retime_samples(
            &[&seqs[0][from..=to], &seqs[1][from..=to]],
            &[&l, &l],
            DT,
            &at_least[from..to],
        );
        let base = *t.last().unwrap();
        t.extend(piece[1..].iter().map(|x| base + x));
        from = to;
    }
    // sample i of seqs ends frame STEP i - 1: each frame's end between
    let n = script.tips.len();
    let mut dt = Vec::with_capacity(n);
    let mut prev = 0.0;
    for f in 0..n {
        let i = (f + 1) as f64 / STEP as f64;
        let k = i.floor() as usize;
        let end = if k + 1 < m {
            t[k] + (t[k + 1] - t[k]) * (i - k as f64)
        } else {
            t[m - 1] + (i - (m - 1) as f64) * STEP as f64 / script.fps
        };
        dt.push(end - prev);
        prev = end;
    }
    (t, dt)
}

/// `path` with its first sample twice: held at the start.
fn with_start(path: &[Vec<f64>]) -> Vec<Vec<f64>> {
    std::iter::once(path[0].clone())
        .chain(path.iter().cloned())
        .collect()
}

/// The least time (s) `arm` takes to move its fingertips from `from` to
/// `to` along a straight line, eased from rest to rest, within
/// [`PACE_MARGIN`] of its joint limits: its joints along the line by IK
/// (as [`track`] follows it, from the tilt [`wanted_tilt`] asks at
/// `from`), timed to the fastest and most accelerating joint. 0 if they
/// cannot be found.
fn move_secs(arm: &SerialChain, from: DVec3, to: DVec3, toward: f64) -> f64 {
    const N: usize = 12;
    if from.distance(to) < 1e-4 {
        return 0.0;
    }
    let reach = (from - arm.base.translation).truncate().length();
    let pose = hand_pose(from, toward, wanted_tilt(from.z, reach));
    let Ok(start) = arm.solve_pose_ik(pose, &HOME, 100) else {
        return 0.0;
    };
    let line: Vec<DVec3> = (1..=N)
        .map(|i| from.lerp(to, i as f64 / N as f64))
        .collect();
    let Some(path) = track(arm, &start.q, &line, toward) else {
        return 0.0;
    };
    let qs: Vec<&[f64]> = std::iter::once(start.q.as_slice())
        .chain(path.iter().map(Vec::as_slice))
        .collect();
    let l = cell_limits();
    let n = N as f64;
    let half_pi = std::f64::consts::FRAC_PI_2;
    // the fingertips, eased, peak at pi / 2 their mean speed
    let mut secs: f64 = half_pi * from.distance(to) / (PACE_MARGIN * TIP_SPEED);
    for i in 0..7 {
        let (v, a) = (PACE_MARGIN * l.velocity[i], PACE_MARGIN * l.acceleration[i]);
        // the joint's rate and curvature along the line (per unit of it)
        let rate = qs
            .windows(2)
            .map(|w| ((w[1][i] - w[0][i]) * n).abs())
            .fold(0.0, f64::max);
        let bend = qs
            .windows(3)
            .map(|w| ((w[2][i] - 2.0 * w[1][i] + w[0][i]) * n * n).abs())
            .fold(0.0, f64::max);
        // eased over T: the line's rate peaks at pi / 2T, its
        // acceleration at pi^2 / 2T^2
        secs = secs
            .max(half_pi * rate / v)
            .max(((half_pi * half_pi * bend + 2.0 * half_pi * half_pi * rate) / a).sqrt());
    }
    secs
}

/// Both arms' joints at every control step: the times (s, from 0) and
/// each arm's joints then.
type Fine = (Vec<f64>, [Vec<Vec<f64>>; 2]);

thread_local! {
    /// The cloth as [`play_take`] last had it when the hands were about
    /// to let go of it (for the probes).
    static LAID: RefCell<Option<Cloth>> = const { RefCell::new(None) };
}

/// A take as the robot would play it: both arms on their joint paths
/// `seqs` passed at `times` (frame `f` of the take ending at `ends[f]`),
/// the cloth moved by the arms' own fingertips. Each catching hand is
/// servoed onto its particle as the cloth now is over the last
/// [`SERVO_S`] before it closes, and drawn back onto its path over the
/// [`SERVO_S`] after, within [`SERVO_SPEED`] and [`SERVO_ACC`] of its
/// path; if it is not within [`CATCH_TOL_M`] when it should close, the
/// plan waits (both arms still, the servo on, faster) for up to
/// [`CATCH_WAIT_S`]. Each arm follows all that within [`OUTPUT_SHARE`] of
/// its joint limits, controlled every 1 / fps at most. The script as
/// played, the cloth at its end, both arms' joints at every control step,
/// and the furthest a caught particle was from the fingertips (m).
fn play_take(
    cloth: &Cloth,
    take: &TwoHandScript,
    hand: [usize; 2],
    seqs: &[Vec<Vec<f64>>; 2],
    times: &[f64],
    ends: &[f64],
) -> (TwoHandScript, Cloth, Fine, f64) {
    let arms = [arm(), arm2()];
    let n = take.tips.len();
    let mut script = TwoHandScript {
        fps: take.fps,
        tips: Vec::with_capacity(n),
        events: Vec::new(),
        phases: Vec::new(),
        frame_dt: Vec::with_capacity(n),
        jaws: Vec::new(),
        edge: Vec::new(),
    };
    let at_t = |k: usize, t: f64| joints_at(&seqs[k], times, t);
    // (first frame of the servoing, frame it closes, its hand, particle)
    let catches: Vec<(usize, usize, usize, usize)> = take
        .events
        .iter()
        .filter_map(|&(fe, e)| match e {
            HandEvent::Grasp { hand: h, particle } => {
                let free_from = take
                    .events
                    .iter()
                    .filter(|&&(g, e2)| g < fe && e2 == HandEvent::Release { hand: h })
                    .map(|&(g, _)| g)
                    .max()
                    .unwrap_or(0);
                let fe = fe.max(1);
                let from = (free_from..fe)
                    .find(|&f| ends[fe - 1] - ends[f] <= SERVO_S)
                    .unwrap_or(fe);
                Some((from, fe, h, particle))
            }
            HandEvent::Release { .. } => None,
        })
        .collect();
    let mut c = cloth.clone();
    // each hand's offset from its path, its rate, and the offset it had
    // when it closed, and when
    let mut off = [DVec3::ZERO; 2];
    let mut vel = [DVec3::ZERO; 2];
    let mut closed_off = [DVec3::ZERO; 2];
    let mut closed_at = [f64::NEG_INFINITY; 2];
    let mut miss: f64 = 0.0;
    let mut dq = [vec![0.0; 7], vec![0.0; 7]];
    let mut dqv = [vec![0.0; 7], vec![0.0; 7]];
    let lim = cell_limits();
    // each arm's joints as played, their rates, and what they follow
    let mut qo = [seqs[0][0].clone(), seqs[1][0].clone()];
    let mut qv = [vec![0.0; 7], vec![0.0; 7]];
    let mut qref = qo.clone();
    let mut tips = [DVec3::ZERO; 2];
    for k in 0..2 {
        tips[hand[k]] = arms[k].end_effector(&seqs[k][0]).translation;
    }
    let (mut f, mut waited) = (0, 0.0);
    // the frame whose events are out, the frame the hand has closed in
    // for, and how long (s) the arms still hold for the gripper
    let (mut emitted, mut closed_for, mut grip_left) = (usize::MAX, usize::MAX, 0.0);
    // the cloth a frame ago, and that frame's length
    let mut was = c.positions().to_vec();
    let mut last_dt = 1.0 / take.fps;
    let mut phase = 0;
    // both arms' joints every control step (at most 1 / fps), from 0 s
    let mut fine_t = vec![0.0];
    let mut fine: [Vec<Vec<f64>>; 2] = [vec![seqs[0][0].clone()], vec![seqs[1][0].clone()]];
    while f < n {
        // the take's events at f, unless a hand would close too far off;
        // the arms still while a hand closes, and after one opens
        let catching = emitted != f
            && waited < CATCH_WAIT_S
            && take.events.iter().any(|&(g, e)| {
                g == f
                    && matches!(e, HandEvent::Grasp { hand: h, particle }
                        if c.positions()[particle].distance(tips[h]) > CATCH_TOL_M)
            });
        let grasp_at = |f: usize| {
            take.events
                .iter()
                .any(|&(g, e)| g == f && matches!(e, HandEvent::Grasp { .. }))
        };
        if !catching && emitted != f && closed_for != f && grasp_at(f) {
            closed_for = f;
            grip_left = GRIP_S;
        }
        let before = if f == 0 { 0.0 } else { ends[f - 1] };
        let out = script.tips.len();
        if !catching && grip_left <= 1e-9 && emitted != f {
            emitted = f;
            while phase < take.phases.len() && take.phases[phase].0 <= f {
                if cfg!(test) && take.phases[phase].1 == "let go" {
                    // the cloth laid, the hands about to let go
                    LAID.with(|l| *l.borrow_mut() = Some(c.clone()));
                }
                script.phases.push((out, take.phases[phase].1.clone()));
                phase += 1;
            }
            for &(g, e) in &take.events {
                if g == f {
                    script.events.push((out, e));
                    if let HandEvent::Grasp { hand: h, particle } = e {
                        // the pads close as the hand is turned now
                        let k = usize::from(hand[1] == h);
                        let m = arms[k].end_effector(&qo[k]).matrix3;
                        if take.edge.contains(&(g, h)) {
                            // a finger under the top layer's free edge
                            script.edge.push((out, h));
                        } else if AIR_PADS.get() {
                            script.jaws.push((out, h, [m.x_axis, m.z_axis]));
                        }
                        miss = miss.max(c.positions()[particle].distance(tips[h]));
                        closed_off[h] = off[h];
                        closed_at[h] = before;
                    }
                    if let HandEvent::Release { .. } = e {
                        grip_left = GRIP_S;
                    }
                }
            }
        }
        let gripping = grip_left > 1e-9;
        let wait = catching || gripping;
        let (t_end, dt) = if gripping {
            grip_left -= 1.0 / take.fps;
            (before, 1.0 / take.fps)
        } else if catching {
            waited += 1.0 / take.fps;
            (before, 1.0 / take.fps)
        } else {
            waited = 0.0;
            (ends[f], ends[f] - before)
        };
        // the arms are controlled in steps of 1 / fps at most, so their
        // accelerations are limited however long the frame lasts
        let parts = ((dt * take.fps - 1e-6).ceil() as usize).max(1);
        let h_s = dt / parts as f64;
        let mut next = [DVec3::ZERO; 2];
        for part in 1..=parts {
            let t = if wait {
                before
            } else {
                before + (t_end - before) * part as f64 / parts as f64
            };
            for k in 0..2 {
                let h = hand[k];
                let qp = at_t(k, t);
                let (mut want, mut want_v) = (DVec3::ZERO, DVec3::ZERO);
                for &(from, fe, ch, i) in &catches {
                    if ch == h && (from..=fe).contains(&f) && (f < fe || wait) {
                        let w = ease(1.0 - (ends[fe - 1] - t) / SERVO_S);
                        let aim = arms[k].end_effector(&at_t(k, ends[fe - 1])).translation;
                        want = (c.positions()[i] - aim) * w;
                        // and its velocity: a swinging corner is followed,
                        // not chased
                        want_v = (c.positions()[i] - was[i]) / last_dt * w;
                    }
                }
                if t >= closed_at[h] && t - closed_at[h] < SERVO_S {
                    want = closed_off[h] * (1.0 - ease((t - closed_at[h]) / SERVO_S));
                }
                // a critically damped follower, its rate and acceleration
                // capped; while the plan waits it may move faster
                let boost = if catching { SERVO_WAIT_BOOST } else { 1.0 };
                let omega = 2.0 * std::f64::consts::PI * SERVO_HZ * boost.sqrt();
                let acc = (omega * omega * (want - off[h]) + 2.0 * omega * (want_v - vel[h]))
                    .clamp_length_max(SERVO_ACC * boost);
                vel[h] = (vel[h] + acc * h_s).clamp_length_max(SERVO_SPEED * boost);
                off[h] += vel[h] * h_s;
                let mut qk = qp.clone();
                if off[h].length() > 1e-6 {
                    // the fingertips only (a pinch does not mind the hand
                    // turned a little): damped least squares from where the
                    // arm is, the least joint motion that gets there
                    let seed: Vec<f64> = qp.iter().zip(&dq[k]).map(|(p, d)| p + d).collect();
                    let target = arms[k].end_effector(&qp).translation + off[h];
                    if let Ok((qr, _)) = arms[k].solve_position_ik(target, &seed, 30) {
                        qk = qr;
                    }
                }
                // the joints' change from the path follows the IK's within
                // the share of the joint limits the path leaves free (all
                // of them while it waits), braking in time
                let share = if catching {
                    SERVO_WAIT_SHARE
                } else {
                    SERVO_SHARE
                };
                for i in 0..qk.len() {
                    let err = qk[i] - qp[i] - dq[k][i];
                    let (vmax, amax) = (share * lim.velocity[i], share * lim.acceleration[i]);
                    let want = err.signum()
                        * (err.abs() / SERVO_SMOOTH_S)
                            .min((2.0 * amax * err.abs()).sqrt())
                            .min(vmax);
                    dqv[k][i] += (want - dqv[k][i]).clamp(-amax * h_s, amax * h_s);
                    dq[k][i] += dqv[k][i] * h_s;
                }
                // the arm itself follows that within the joint limits,
                // the reference's own rate fed forward, braking in time
                for i in 0..qk.len() {
                    let (vmax, amax) = (
                        OUTPUT_SHARE * lim.velocity[i],
                        OUTPUT_SHARE * lim.acceleration[i],
                    );
                    let r = qp[i] + dq[k][i];
                    let ref_v = (r - qref[k][i]) / h_s;
                    let err = r - qo[k][i];
                    let fix = err.signum()
                        * (err.abs() / SERVO_SMOOTH_S).min((2.0 * amax * err.abs()).sqrt());
                    let want = (ref_v + fix).clamp(-vmax, vmax);
                    qv[k][i] += (want - qv[k][i]).clamp(-amax * h_s, amax * h_s);
                    qref[k][i] = r;
                    qo[k][i] += qv[k][i] * h_s;
                }
                fine[k].push(qo[k].clone());
                next[h] = arms[k].end_effector(&qo[k]).translation;
            }
            fine_t.push(fine_t.last().unwrap() + h_s);
            // the cloth steps with the arms: frames of 1 / fps at most,
            // as the take was simulated
            let out = script.tips.len();
            script.tips.push(next);
            script.frame_dt.push(h_s);
            was = c.positions().to_vec();
            last_dt = h_s;
            script.step(&mut c, out);
            tips = next;
        }
        if !wait {
            f += 1;
        }
    }
    (script, c, (fine_t, fine), miss)
}

/// The share of its flat area `cloth` covers once it has come to rest, as
/// the page goes on simulating it (up to 6 s, until [`Rest`] says so).
/// The cloth once it has come to rest on the table (at most 6 s).
fn settled(cloth: &Cloth) -> Cloth {
    let mut c = cloth.clone();
    let mut rest = Rest::default();
    rest.wake(&c);
    for _ in 0..360 {
        c.step(CLOTH_DT, DVec3::ZERO);
        rest.stepped(&c);
        if rest.asleep {
            break;
        }
    }
    c
}

/// Steps over which the page judges whether a towel has come to rest.
const REST_STEPS: u32 = 30;
/// How far (m) its particles may move on average over [`REST_STEPS`] for
/// a towel to be at rest: under 2 mm/s. Its speed is no guide: layers in
/// contact buzz in place, a fraction of a millimetre, and never stop.
const REST_DRIFT_M: f64 = REST_STEPS as f64 * CLOTH_DT * 2e-3;

/// Whether a towel has come to rest: judged every [`REST_STEPS`] steps
/// from where its particles were the last time.
#[derive(Default)]
struct Rest {
    ago: Vec<DVec3>,
    since: u32,
    asleep: bool,
}

impl Rest {
    /// Something moved the towel: judge afresh from where it is now.
    fn wake(&mut self, c: &Cloth) {
        self.ago = c.positions().to_vec();
        self.since = 0;
        self.asleep = false;
    }

    /// After one step of `c`.
    fn stepped(&mut self, c: &Cloth) {
        self.since += 1;
        if self.since < REST_STEPS {
            return;
        }
        let p = c.positions();
        let drift = if self.ago.len() == p.len() {
            p.iter()
                .zip(&self.ago)
                .map(|(a, b)| a.distance(*b))
                .sum::<f64>()
                / p.len() as f64
        } else {
            f64::INFINITY
        };
        self.asleep = c.pinched().is_none() && drift < REST_DRIFT_M;
        self.ago = p.to_vec();
        self.since = 0;
    }
}

/// Works out the two-handed spread of `cloth` with arm `first` (0 or 1)
/// lifting it first, and both arms' joints along it, within the Panda's
/// joint speed and acceleration limits: the take is simulated with each
/// move as long as the arms need for it ([`move_secs`],
/// `Cloth::hang_and_lay_timed`), its joints paced to the limits
/// ([`take_pace`]), and the take played again as the arms would
/// ([`play_take`]), the catches servoed on the cloth.
fn two_arm_plan(cloth: &Cloth, q: [&[f64]; 2], way: usize, takes: &mut Takes) -> Res<TwoArmPlan> {
    let (first, between) = (way % 2, way >= FIRST_WAYS);
    // the cloth's own take, paced for the hands as they come, is the same
    // with the hands turned; where the turned hands cannot play it, a
    // take paced for them
    let take = takes[take_of(way)]
        .get_or_insert_with(|| two_arm_take(cloth, q, first, between))
        .clone();
    TURN_HANDS.set(turned(way));
    let mut plan = take.and_then(|t| two_arm_plan_as(cloth, q, first, t));
    if turned(way) && plan.is_err() {
        plan = two_arm_take(cloth, q, first, between)
            .and_then(|t| two_arm_plan_as(cloth, q, first, t))
            .map(|p| TwoArmPlan {
                fresh_take: true,
                ..p
            });
    }
    TURN_HANDS.set(false);
    plan.map(|p| TwoArmPlan { way, ..p })
}

/// Two arms turning back a fold the cloth lies with ([`Cloth::flip_fold`]),
/// from joints `q`: either arm taking either point, planned on `planned`
/// (the cloth as it is seen), the flatter of those that keep the arms
/// 1 cm apart, and that take played on `played` (the
/// cloth as it really is): the plan, and the cloth it leaves, settled
/// (`None` where it could not be played there).
fn two_arm_flip(
    planned: &Cloth,
    played: &Cloth,
    q: [&[f64]; 2],
) -> Res<(TwoArmPlan, Option<Cloth>)> {
    let arms = [arm(), arm2()];
    let hand = hands(0);
    let tips = [0, 1].map(|k| arms[k].end_effector(q[k]).translation);
    let min_secs = |from: [DVec3; 2], to: [DVec3; 2]| -> f64 {
        (0..2)
            .map(|k| move_secs(&arms[k], from[hand[k]], to[hand[k]], TOWARD[k]))
            .fold(0.0, f64::max)
    };
    let mut best: Option<(TwoArmPlan, TwoHandScript)> = None;
    let mut failed = None;
    for swap in [false, true] {
        let Some((take, _)) = planned.flip_fold(reachable, tips, -TOWARD[0], &min_secs, swap)
        else {
            return Err("no edge lies folded back".into());
        };
        match two_arm_plan_as(planned, q, 0, take.clone()) {
            Ok(p) if p.limit_use <= 1.0 + 1e-6 && p.gap >= CLEAR_M => {
                if best.as_ref().is_none_or(|(b, _)| p.settled > b.settled) {
                    best = Some((p, take));
                }
            }
            Ok(p) => failed = failed.or(Some(format!("the arms {:.0} mm apart", 1e3 * p.gap))),
            Err(e) => failed = failed.or(Some(e)),
        }
    }
    let (p, take) = best.ok_or_else(|| failed.unwrap_or_default())?;
    let got = if std::ptr::eq(planned, played) {
        p.after.clone()
    } else {
        two_arm_plan_as(played, q, 0, take)
            .ok()
            .and_then(|r| r.after)
    };
    Ok((p, got))
}

/// What a real cell does not know exactly, for [`cloth_two_check`]: the
/// cloth as the robot plays on it, against the one it planned on.
const CHECKS: [(&str, f64, [f64; 2]); 4] = [
    ("a slipperier table (friction ×0.5)", 0.5, [0.0, 0.0]),
    ("a grippier table (friction ×1.5)", 1.5, [0.0, 0.0]),
    (
        "the cloth 1 cm off in x from where it was seen",
        1.0,
        [0.01, 0.0],
    ),
    (
        "the cloth 1 cm off in y from where it was seen",
        1.0,
        [0.0, 0.01],
    ),
];

/// Plays the plan `way` (its take simulated afresh where `fresh`) on the
/// cloth as [`CHECKS`] `check` has it, instead of as it was planned on:
/// the same joint paths, the catches servoed onto the cloth as it is.
fn two_arm_check(
    cloth: &Cloth,
    q: [&[f64]; 2],
    way: usize,
    fresh: bool,
    takes: &mut Takes,
    check: usize,
) -> Res<f64> {
    let (_, friction, off) = CHECKS[check];
    two_arm_replay(cloth, q, way, fresh, takes, friction, off).map(|p| p.settled)
}

/// Plays the plan `way` (its take simulated afresh where `fresh`) on the
/// cloth with the table's friction times `friction` and the cloth moved
/// by `off` (m, in x and y) from where it was planned on.
fn two_arm_replay(
    cloth: &Cloth,
    q: [&[f64]; 2],
    way: usize,
    fresh: bool,
    takes: &mut Takes,
    friction: f64,
    off: [f64; 2],
) -> Res<TwoArmPlan> {
    let mut played = cloth.clone();
    played.friction *= friction;
    played.shift(DVec3::new(off[0], off[1], 0.0));
    let (first, between) = (way % 2, way >= FIRST_WAYS);
    TURN_HANDS.set(turned(way));
    let take = if fresh {
        two_arm_take(cloth, q, first, between)
    } else {
        TURN_HANDS.set(false);
        let t = takes[take_of(way)]
            .get_or_insert_with(|| two_arm_take(cloth, q, first, between))
            .clone();
        TURN_HANDS.set(turned(way));
        t
    };
    let plan = take.and_then(|t| two_arm_plan_as(&played, q, first, t));
    TURN_HANDS.set(false);
    plan
}

/// The two-arm take each arm lifting first leads to (indexed by
/// [`take_of`]), worked out once for all the ways that arm lifts first
/// and holds the cloth up where they do.
type Takes = [Option<Res<TwoHandScript>>; 4];

/// The script hand each arm is, with arm `first` lifting first.
fn hands(first: usize) -> [usize; 2] {
    if first == 0 {
        [0, 1]
    } else {
        [1, 0]
    }
}

/// The first arm stands at -x and faces +x; the second the other way.
const TOWARD: [f64; 2] = [1.0, -1.0];

/// The cloth's two-handed take with arm `first` lifting first, each move
/// as long as the slower arm needs for it (the hands turned as
/// [`TURN_HANDS`] says).
fn two_arm_take(cloth: &Cloth, q: [&[f64]; 2], first: usize, between: bool) -> Res<TwoHandScript> {
    let arms = [arm(), arm2()];
    let hand = hands(first);
    let mut tips = [DVec3::ZERO; 2];
    for k in 0..2 {
        tips[hand[k]] = arms[k].end_effector(q[k]).translation;
    }
    let min_secs = |from: [DVec3; 2], to: [DVec3; 2]| -> f64 {
        (0..2)
            .map(|k| move_secs(&arms[k], from[hand[k]], to[hand[k]], TOWARD[k]))
            .fold(0.0, f64::max)
    };
    let (take, _) = cloth
        .hang_and_lay_held(reachable_by_both, tips, -TOWARD[first], &min_secs, between)
        .ok_or("the flat towel would not fit in reach")?;
    Ok(take)
}

/// How many times longer than the cloth's own take the arms may need to
/// play it (1.3 to 1.7 times on the takes of a scarf looked at).
const MAX_PACED: f64 = 4.0;

/// Joint paths this far into each other (m) at the take's own samples
/// are not played through to see how far: as played they came within
/// 2.3 cm of it (8 crumples), and a plan whose arms touch is never done.
const SURE_TOUCH_M: f64 = 0.03;

fn two_arm_plan_as(
    cloth: &Cloth,
    q: [&[f64]; 2],
    first: usize,
    take: TwoHandScript,
) -> Res<TwoArmPlan> {
    let arms = [arm(), arm2()];
    let toward = TOWARD;
    let hand = hands(first);
    let unpaced_s = take.duration();
    let paths = take_joints(&take, q, hand)?;
    let planned_gap = paths[0]
        .iter()
        .zip(&paths[1])
        .map(|(x, y)| arms[0].gap_to(x, &arms[1], y))
        .fold(f64::INFINITY, f64::min);
    if planned_gap < -SURE_TOUCH_M {
        return Err(format!(
            "the arms would touch ({:.0} mm)",
            -1e3 * planned_gap
        ));
    }
    let (times, pace) = take_pace(&take, &paths);
    let seqs = paths.each_ref().map(|p| with_start(p));
    let ends: Vec<f64> = pace
        .iter()
        .scan(0.0, |t, d| {
            *t += d;
            Some(*t)
        })
        .collect();
    // a take the arms could only keep to at a crawl somewhere (once, a
    // frame of 2e14 s, a scarf held up between the arms) is not played:
    // the simulation of it would not end
    let paced_s = ends.last().copied().unwrap_or(0.0);
    if paced_s.is_nan() || paced_s > MAX_PACED * unpaced_s.max(1.0) {
        return Err(format!(
            "the arms would take {paced_s:.3e} s over a {unpaced_s:.0} s move: not done"
        ));
    }
    LAID.with(|l| l.borrow_mut().take());
    let (script, after, (fine_t, fine), catch_miss) =
        play_take(cloth, &take, hand, &seqs, &times, &ends);
    let laid = LAID.with(|l| l.borrow_mut().take());
    if catch_miss > PINCH_RADIUS_M {
        return Err(format!(
            "a hand would miss what it catches by {:.0} mm",
            1e3 * catch_miss
        ));
    }
    // every DT, as played
    let ends = script.frame_ends();
    let l = cell_limits();
    let paths: [Vec<Vec<f64>>; 2] = std::array::from_fn(|k| sample_at(&fine[k], &fine_t, DT));
    let used = (0..2)
        .map(|k| limit_use(&seqs[k][0], &paths[k], &l, DT))
        .fold(0.0, f64::max);
    // the script frame each sample ends with
    let frames: Vec<usize> = (1..=paths[0].len())
        .map(|j| {
            ends.partition_point(|&e| e <= j as f64 * DT + 1e-9)
                .saturating_sub(1)
        })
        .collect();
    let held = holding(&script);
    let gap_along = |a: &[Vec<f64>], b: &[Vec<f64>]| {
        a.iter()
            .zip(b)
            .map(|(x, y)| arms[0].gap_to(x, &arms[1], y))
            .fold(f64::INFINITY, f64::min)
    };
    // turning the hands, and back to the ready pose, within the limits
    // (as played, with as much to spare)
    let mut near = cell_limits();
    near.velocity.iter_mut().for_each(|v| *v *= OUTPUT_SHARE);
    near.acceleration
        .iter_mut()
        .for_each(|a| *a *= OUTPUT_SHARE);
    let even = |seqs: [Vec<Vec<f64>>; 2]| -> [Vec<Vec<f64>>; 2] {
        // the fingertips within the same share of TIP_SPEED
        let at_least: Vec<f64> = (1..seqs[0].len())
            .map(|i| {
                (0..2)
                    .map(|k| {
                        arms[k]
                            .end_effector(&seqs[k][i])
                            .translation
                            .distance(arms[k].end_effector(&seqs[k][i - 1]).translation)
                    })
                    .fold(0.0, f64::max)
                    / (OUTPUT_SHARE * TIP_SPEED)
            })
            .collect();
        let t = retime_samples(&[&seqs[0], &seqs[1]], &[&near, &near], DT, &at_least);
        [sample_at(&seqs[0], &t, DT), sample_at(&seqs[1], &t, DT)]
    };
    let turn = even(std::array::from_fn(|k| {
        std::iter::once(q[k].to_vec())
            .chain(lerp_q(q[k], &paths[k][0], 0.8))
            .collect()
    }));
    let gap = gap_along(&paths[0], &paths[1]).min(gap_along(&turn[0], &turn[1]));
    // back to the ready pose: up 12 cm, then home together or one after
    // the other, whichever keeps them further apart
    let mut up: [Vec<Vec<f64>>; 2] = [Vec::new(), Vec::new()];
    for k in 0..2 {
        let end = paths[k].last().cloned().unwrap_or_else(|| q[k].to_vec());
        let at = arms[k].end_effector(&end).translation;
        let rise: Vec<DVec3> = (1..=24)
            .map(|i| at + DVec3::Z * (0.12 * ease(f64::from(i) / 24.0)))
            .collect();
        up[k] = track(&arms[k], &end, &rise, toward[k]).unwrap_or_else(|| vec![end; 24]);
    }
    let raised = [up[0].last().unwrap().clone(), up[1].last().unwrap().clone()];
    let together = [
        lerp_q(&raised[0], &HOME, 1.5),
        lerp_q(&raised[1], &HOME, 1.5),
    ];
    let n = together[0].len();
    // arm k goes home while the other waits raised, then the other
    let after_other = |k: usize| -> [Vec<Vec<f64>>; 2] {
        let mut out: [Vec<Vec<f64>>; 2] = [Vec::new(), Vec::new()];
        out[k] = together[k]
            .iter()
            .cloned()
            .chain(std::iter::repeat_n(HOME.to_vec(), n))
            .collect();
        out[1 - k] = std::iter::repeat_n(raised[1 - k].clone(), n)
            .chain(together[1 - k].iter().cloned())
            .collect();
        out
    };
    let home = [together.clone(), after_other(0), after_other(1)]
        .map(|w| {
            even(std::array::from_fn(|k| {
                std::iter::once(paths[k].last().unwrap().clone())
                    .chain(smooth(paths[k].last().unwrap(), &up[k]))
                    .chain(w[k].iter().cloned())
                    .collect()
            }))
        })
        .into_iter()
        .max_by(|a, b| gap_along(&a[0], &a[1]).total_cmp(&gap_along(&b[0], &b[1])))
        .expect("three ways");
    let gap = gap.min(gap_along(&home[0], &home[1]));
    let limit_use = (0..2)
        .map(|k| {
            limit_use(q[k], &turn[k], &l, DT).max(limit_use(
                paths[k].last().unwrap(),
                &home[k],
                &l,
                DT,
            ))
        })
        .fold(used, f64::max);
    let rested = settled(&after);
    Ok(TwoArmPlan {
        way: 0,
        fresh_take: false,
        turned: TURN_HANDS.get(),
        script,
        settled: rested.coverage(),
        after: Some(rested),
        laid,
        hand,
        frames,
        held,
        turn,
        paths,
        home,
        gap,
        limit_use,
        unpaced_s,
        catch_miss,
    })
}

/// The least the arms keep apart in a two-armed plan (m).
const CLEAR_M: f64 = 0.01;
/// A two-armed plan leaving the cloth this flat (with the arms apart and
/// within their limits) is done without trying the other arm first.
const GOOD_ENOUGH: f64 = 0.9;

/// Whether `p` is good enough not to try another way.
fn good_enough(p: &TwoArmPlan) -> bool {
    p.limit_use <= 1.0 + 1e-6 && p.gap >= CLEAR_M && p.settled >= GOOD_ENOUGH
}

/// A cloth covering this share of its flat area is already spread: the
/// two arms do not plan to spread it.
const ALREADY_FLAT: f64 = 0.98;

/// Refuses at once a cloth that is already spread.
fn not_flat_yet(cloth: &Cloth) -> Res<()> {
    let c = cloth.coverage();
    if c >= ALREADY_FLAT {
        return Err(format!(
            "it is already {:.0}% flat: nothing to spread",
            100.0 * c
        ));
    }
    Ok(())
}

/// The two-arm plans tried at most: either arm first, hands as they come
/// then turned, the cloth held up over where it lay; then, only where
/// none of those keeps the arms [`CLEAR_M`] apart and leaves it flatter
/// ([`usable`]), the same four with it held up between the arms.
const WAYS: usize = 8;
/// The ways tried first, holding the cloth up over where it lay: held
/// between the arms instead, 17 of 22 crumples were done as before (two
/// others refused), but they kept less flat as the checks played them
/// (worst of four, mean 0.65 against 0.70).
const FIRST_WAYS: usize = 4;

/// Whether way `way` turns the hands.
fn turned(way: usize) -> bool {
    way % 4 >= 2
}

/// Which take of [`Takes`] way `way` plays.
fn take_of(way: usize) -> usize {
    way % 2 + 2 * usize::from(way >= FIRST_WAYS)
}

/// Whether `p` may be done on a cloth `before` flat: the arms
/// [`CLEAR_M`] apart, within their limits, and the cloth left flatter.
fn usable(p: &TwoArmPlan, before: f64) -> bool {
    p.limit_use <= 1.0 + 1e-6 && p.gap >= CLEAR_M && p.settled > before
}

/// Works out the two-armed spread `way` (below [`WAYS`]: arm `way % 2`
/// lifting first, hands turned from 2) and keeps it for `cloth_two`: one
/// call each, so the page can show progress. It starts afresh from the
/// cloth now with way 0, or from `cloth` where given (a planning worker's
/// copy of [`cloth_two_begin`]'s), and with `export` replies with the plan
/// itself, for [`cloth_two_add`].
fn cloth_two_plan(req: &Value) -> Res<Value> {
    let q = joints(&req["q"], &arm())?;
    let q2 = joints(&req["q2"], &arm2())?;
    let way = req["way"].as_u64().unwrap_or(0).min(WAYS as u64 - 1) as usize;
    let given: Option<Cloth> = match req.get("cloth") {
        Some(v) => Some(serde_json::from_value(v.clone()).map_err(|e| format!("cloth: {e}"))?),
        None => None,
    };
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        if given.is_some() || way == 0 || sim.two_from.is_none() {
            sim.two.clear();
            sim.two_takes = Default::default();
            sim.two_from = Some(given.unwrap_or_else(|| sim.cloth.clone()));
        }
        let from = sim.two_from.clone().expect("set above");
        not_flat_yet(&from)?;
        let plan = two_arm_plan(&from, [&q, &q2], way, &mut sim.two_takes);
        let mut reply = match &plan {
            Ok(p) => json!({
                "predicted": p.settled,
                "arm_gap": finite(p.gap),
                "enough": good_enough(p),
                "usable": usable(p, from.coverage()),
            }),
            Err(e) => json!({ "failed": e }),
        };
        if let Ok(p) = plan {
            if req["export"].as_bool() == Some(true) {
                reply["plan"] = serde_json::to_value(&p).map_err(|e| e.to_string())?;
            }
            sim.two.push(p);
        }
        Ok(reply)
    })
}

/// Starts planning the two-armed spread from the cloth as it is now, for
/// planning workers: the cloth, for [`cloth_two_plan`]'s `cloth`.
fn cloth_two_begin() -> Res<Value> {
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        not_flat_yet(&sim.cloth)?;
        sim.two.clear();
        sim.two_takes = Default::default();
        sim.two_from = Some(sim.cloth.clone());
        let cloth = serde_json::to_value(&sim.cloth).map_err(|e| e.to_string())?;
        Ok(json!({ "cloth": cloth }))
    })
}

/// How the plan `way` (see [`two_arm_check`]) does on the cloth as
/// [`CHECKS`] `check` has it, for a planning worker while the arms play it:
/// from the worker's own cloth and takes ([`cloth_two_plan`]).
fn cloth_two_check(req: &Value) -> Res<Value> {
    let q = joints(&req["q"], &arm())?;
    let q2 = joints(&req["q2"], &arm2())?;
    let way = req["way"].as_u64().unwrap_or(0).min(WAYS as u64 - 1) as usize;
    let check = req["check"]
        .as_u64()
        .unwrap_or(0)
        .min(CHECKS.len() as u64 - 1) as usize;
    let fresh = req["fresh"].as_bool() == Some(true);
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        let from = sim.two_from.clone().ok_or("no spread planned here")?;
        let got = two_arm_check(&from, [&q, &q2], way, fresh, &mut sim.two_takes, check);
        Ok(match got {
            Ok(s) => json!({ "check": CHECKS[check].0, "settled": s }),
            Err(e) => json!({ "check": CHECKS[check].0, "failed": e }),
        })
    })
}

/// Keeps a plan a planning worker worked out (from [`cloth_two_begin`]'s
/// cloth) for `cloth_two`.
fn cloth_two_add(req: &Value) -> Res<Value> {
    let p: TwoArmPlan =
        serde_json::from_value(req["plan"].clone()).map_err(|e| format!("plan: {e}"))?;
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        if sim.two_from.is_none() {
            return Err("no spread being planned".to_string());
        }
        sim.two.push(p);
        Ok(json!({ "plans": sim.two.len() }))
    })
}

/// Plans the two-handed spread for both arms: fingertip paths by IK at
/// every sample, the jaws closing on the particles the script catches.
/// Plans it with each arm lifting first, then both again with the hands
/// turned (see [`SPIN_PULL`]), stopping at the first [`good_enough`]
/// plan, and keeps the one that leaves the
/// towel flatter with the arms at least 1 cm apart, a point of coverage
/// traded for up to 5 cm more clearance (else the clearer);
/// refuses if they would touch. The towel then plays the script through
/// [`cloth_script_to`].
fn cloth_two(req: &Value) -> Res<Value> {
    let q = joints(&req["q"], &arm())?;
    let q2 = joints(&req["q2"], &arm2())?;
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        // either arm may lift first, the hands as they come or turned:
        // simulate the ways (unless cloth_two_plan has, from the towel as
        // it was then), keep the flattest of those that keep the arms 1 cm
        // apart (else the clearest)
        let mut plans = std::mem::take(&mut sim.two);
        let from = sim
            .two_from
            .take()
            .filter(|_| !plans.is_empty())
            .unwrap_or_else(|| sim.cloth.clone());
        not_flat_yet(&from)?;
        let before = from.coverage();
        let mut failed = None;
        if plans.is_empty() {
            let mut takes: Takes = Default::default();
            for way in 0..WAYS {
                if way == FIRST_WAYS && plans.iter().any(|p| usable(p, before)) {
                    break;
                }
                match two_arm_plan(&from, [&q, &q2], way, &mut takes) {
                    Ok(p) => {
                        let enough = good_enough(&p);
                        plans.push(p);
                        if enough {
                            break;
                        }
                    }
                    Err(e) => failed = failed.or(Some(e)),
                }
            }
        }
        let tried = plans.len();
        let score = |p: &TwoArmPlan| {
            if p.limit_use > 1.0 + 1e-6 {
                // too fast for the arms: only if nothing else is
                p.gap.min(0.0) - 1.0
            } else if p.gap >= CLEAR_M {
                // a point of coverage is worth up to 5 cm more clearance
                1.0 + p.settled + 0.2 * p.gap.min(0.05)
            } else {
                p.gap
            }
        };
        let p = plans
            .into_iter()
            .max_by(|a, b| score(a).total_cmp(&score(b)))
            .ok_or_else(|| failed.unwrap_or_else(|| "neither way round works".into()))?;
        if p.gap <= 0.0 {
            return Err(format!(
                "the arms would touch ({:.0} mm) either way round: not done",
                -1e3 * p.gap
            ));
        }
        if p.limit_use > 1.0 + 1e-6 {
            return Err(format!(
                "the arms would have to move {:.0}% faster than the Panda can: not done",
                100.0 * (p.limit_use - 1.0)
            ));
        }
        if p.settled <= before {
            return Err(format!(
                "it would leave it no flatter ({:.0}% -> {:.0}%): not done",
                100.0 * before,
                100.0 * p.settled
            ));
        }
        let (segs, caught) = two_segments(&p);
        let reply = json!({
            "label": "spread with two hands",
            "segments": segs,
            "before": before,
            "predicted": p.settled,
            "caught": caught,
            "first": if p.hand[0] == 0 { 1 } else { 2 },
            "tried": tried,
            "turned": p.turned,
            "way": p.way,
            "fresh_take": p.fresh_take,
            "checks": CHECKS.len(),
            "arm_gap": finite(p.gap),
            "limit_use": p.limit_use,
            "unpaced_s": p.unpaced_s,
            "catch_miss": p.catch_miss,
            "duration_s": p.script.duration(),
        });
        sim.script = Some(Scripted {
            script: p.script,
            start: from,
            frame: None,
        });
        Ok(reply)
    })
}

/// The page's segments for two-arm plan `p` (each arm's joints and jaw
/// openings, phase by phase), and what each hand catches when.
fn two_segments(p: &TwoArmPlan) -> (Vec<Value>, Vec<Value>) {
    let n = p.script.tips.len();
    // jaw openings: shut while holding, closing over 8 frames before
    // the hand closes over the GRIP_S before it holds, and opens over
    // the GRIP_S after it lets go (the arms still meanwhile)
    let frame_ends = p.script.frame_ends();
    let at = |f: usize| {
        if f == 0 {
            0.0
        } else {
            frame_ends[(f - 1).min(n - 1)]
        }
    };
    let opening = |f: usize, h: usize| -> f64 {
        if p.held[f][h] {
            return 0.0;
        }
        let t = at(f);
        let soon = (f..=n)
            .take_while(|&g| at(g) - t < GRIP_S)
            .find(|&g| p.held[g][h])
            .map(|g| at(g) - t);
        let since = (0..f)
            .rev()
            .take_while(|&g| t - at(g) < GRIP_S)
            .find(|&g| p.held[g][h])
            .map(|g| t - at(g + 1));
        let gap = soon.into_iter().chain(since).fold(GRIP_S, f64::min);
        PINCH_OPEN_M * (gap / GRIP_S).clamp(0.0, 1.0)
    };
    let [pa, pb] = &p.paths;
    let [ha, hb] = p.hand;
    let mut segs = vec![json!({
        "label": "turn both hands",
        "q": p.turn[0],
        "q2": p.turn[1],
        "opening": [OPEN_M, PINCH_OPEN_M],
        "opening2": [OPEN_M, PINCH_OPEN_M],
    })];
    for (k, (f0, label)) in p.script.phases.iter().enumerate() {
        let f1 = p.script.phases.get(k + 1).map_or(n, |x| x.0);
        let idx: Vec<usize> = (0..p.frames.len())
            .filter(|&j| (*f0..f1).contains(&p.frames[j]))
            .collect();
        if idx.is_empty() {
            continue;
        }
        let o: Vec<f64> = idx.iter().map(|&j| opening(p.frames[j], ha)).collect();
        let o2: Vec<f64> = idx.iter().map(|&j| opening(p.frames[j], hb)).collect();
        segs.push(json!({
            "label": label,
            "q": idx.iter().map(|&j| &pa[j]).collect::<Vec<_>>(),
            "q2": idx.iter().map(|&j| &pb[j]).collect::<Vec<_>>(),
            "opening": [o[0], *o.last().unwrap_or(&0.0)],
            "opening2": [o2[0], *o2.last().unwrap_or(&0.0)],
            "o": o,
            "o2": o2,
            "f": idx.iter().map(|&j| p.frames[j]).collect::<Vec<_>>(),
        }));
    }
    let ends = p.script.frame_ends();
    let caught: Vec<Value> = p
        .script
        .events
        .iter()
        .filter_map(|(f, e)| match *e {
            HandEvent::Grasp { hand, particle } => Some(json!({
                "arm": if hand == ha { 1 } else { 2 },
                "particle": particle,
                "s": if *f == 0 { 0.0 } else { ends[*f - 1] },
            })),
            HandEvent::Release { .. } => None,
        })
        .collect();
    segs.push(json!({
        "label": "back to the ready pose",
        "q": p.home[0],
        "q2": p.home[1],
        "opening": [PINCH_OPEN_M, OPEN_M],
        "opening2": [PINCH_OPEN_M, OPEN_M],
    }));
    (segs, caught)
}

/// The least more of its flat area (share) turning a fold back must be
/// predicted to cover for the page to do it ([`cloth_flip`]): of 19
/// crumples laid by two arms, it turned back 6 so, and left them 91.3%
/// flat on average against 89.6%, and 85.9% against 84.2% on four cells
/// the planner did not know (friction ×0.7 and ×1.3, the cloth 1 cm off
/// in −x and in −y), none of the 76 cells less flat.
const FLIP_GAIN: f64 = 0.01;

/// Two arms turn back a fold the towel lies with, as it lies now
/// ([`two_arm_flip`]), if that is predicted to leave it flatter by
/// [`FLIP_GAIN`]: the plan to play, as [`cloth_two`] gives it.
fn cloth_flip(req: &Value) -> Res<Value> {
    let q = joints(&req["q"], &arm())?;
    let q2 = joints(&req["q2"], &arm2())?;
    CLOTH.with(|c| {
        let mut sim = c.borrow_mut();
        let from = sim.cloth.clone();
        not_flat_yet(&from)?;
        let before = from.coverage();
        let (p, _) = two_arm_flip(&from, &from, [&q, &q2])?;
        if p.settled < before + FLIP_GAIN {
            return Err(format!(
                "turning the fold back would leave it no flatter ({:.0}% -> {:.0}%): not done",
                100.0 * before,
                100.0 * p.settled
            ));
        }
        let (segs, caught) = two_segments(&p);
        let reply = json!({
            "label": "turn the fold back",
            "segments": segs,
            "before": before,
            "predicted": p.settled,
            "caught": caught,
            "arm_gap": finite(p.gap),
            "limit_use": p.limit_use,
            "duration_s": p.script.duration(),
        });
        sim.script = Some(Scripted {
            script: p.script,
            start: from,
            frame: None,
        });
        Ok(reply)
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn call(v: Value) -> Value {
        serde_json::from_str(&handle(&v.to_string())).unwrap()
    }

    #[test]
    fn init_fk_and_plan() {
        let init = call(json!({"cmd": "init"}));
        assert_eq!(init["dof"], 7);
        assert_eq!(init["hulls"].as_array().unwrap().len(), 11);
        let fingers = init["hulls"]
            .as_array()
            .unwrap()
            .iter()
            .filter(|h| h["finger"].as_f64().unwrap() != 0.0)
            .count();
        assert_eq!(fingers, 2);
        let fk = call(json!({"cmd": "fk", "q": HOME}));
        assert_eq!(fk["links"].as_array().unwrap().len(), 8);
        let scene = &init["scenes"][1]["boxes"];
        let goal = call(json!({"cmd": "ik", "pos": [0.55, 0.3, 0.25], "yaw": 0.0, "seed": HOME}));
        let goal = goal["q"].clone();
        assert!(goal.is_array(), "{goal}");
        let plan = call(json!({"cmd": "plan", "start": HOME, "goal": goal, "boxes": scene}));
        assert!(plan["q"].as_array().unwrap().len() > 5, "{plan}");
    }

    #[test]
    fn plans_around_a_hand_the_blind_plan_would_hit() {
        let a = arm();
        let mut goal = HOME.to_vec();
        goal[0] += 1.6;
        // the hand where the straight path's tool passes halfway
        let mid: Vec<f64> = HOME.iter().zip(&goal).map(|(x, y)| 0.5 * (x + y)).collect();
        let at = a.end_effector(&mid).translation.to_array();
        let r = call(
            json!({"cmd": "plan_hand", "start": HOME, "goal": goal, "boxes": [],
            "hand": {"pos": at, "leave_s": 2.0, "radius": 0.06}}),
        );
        let info = &r["info"];
        assert!(info.is_object(), "{r}");
        assert!(info["closest_m"].as_f64().unwrap() > 0.0, "{info}");
        assert!(info["blind"]["hits_hand_at_s"].is_number(), "{info}");
        assert_eq!(
            r["q"].as_array().unwrap().len(),
            r["hand"].as_array().unwrap().len()
        );
        assert!(!info["blind"]["q"].as_array().unwrap().is_empty(), "{info}");
        // told to keep to the straight path, it waits instead
        let r = call(
            json!({"cmd": "plan_hand", "start": HOME, "goal": goal, "boxes": [],
            "hand": {"pos": at, "leave_s": 2.0, "radius": 0.06}, "around": false}),
        );
        assert_eq!(r["info"]["proposer"], "direct_joint", "{}", r["info"]);
        assert!(r["info"]["wait_s"].as_f64().unwrap() > 0.5, "{}", r["info"]);
        // it goes around the hand, not waiting for it, however long it stays
        for leave in [1.0, 4.0] {
            let r = call(
                json!({"cmd": "plan_hand", "start": HOME, "goal": goal, "boxes": [],
                "hand": {"pos": at, "leave_s": leave, "radius": 0.06}}),
            );
            let info = &r["info"];
            assert_eq!(info["proposer"], "forecast_detour", "{info}");
            assert!(info["wait_s"].as_f64().unwrap() < 1e-9, "{info}");
            assert!(info["closest_m"].as_f64().unwrap() > 0.0, "{info}");
        }
    }

    #[test]
    fn replans_when_the_hand_does_not_leave_when_forecast() {
        let a = arm();
        let mut goal = HOME.to_vec();
        goal[0] += 1.6;
        let mid: Vec<f64> = HOME.iter().zip(&goal).map(|(x, y)| 0.5 * (x + y)).collect();
        let at = a.end_effector(&mid).translation.to_array();
        let run = |around: bool, actual: f64, replan: bool| {
            call(
                json!({"cmd": "plan_hand", "start": HOME, "goal": goal, "boxes": [],
                "around": around, "replan": replan,
                "hand": {"pos": at, "leave_s": 2.0, "actual_leave_s": actual, "radius": 0.06}}),
            )["info"]
                .clone()
        };
        // it stays 1.5 s or 4 s longer: the straight plan kept would hit it,
        // replanned the arm waits on and arrives clear of it
        for actual in [3.5, 6.0] {
            let i = run(false, actual, true);
            assert!(i["kept"]["hits_hand_at_s"].is_number(), "{i}");
            assert!(!i["replans"].as_array().unwrap().is_empty(), "{i}");
            assert!(i["closest_m"].as_f64().unwrap() > 0.0, "{i}");
            assert!(i["arrived_s"].as_f64().unwrap() > actual, "{i}");
        }
        // without replanning the arm plays the first plan into the hand
        let i = run(false, 3.5, false);
        assert!(i["closest_m"].as_f64().unwrap() <= 0.0, "{i}");
        // it leaves a second early: replanned, the arm goes sooner
        let early = run(false, 1.0, true);
        let on_time = run(false, 2.0, true);
        assert!(
            early["arrived_s"].as_f64().unwrap() < on_time["arrived_s"].as_f64().unwrap(),
            "{early} {on_time}"
        );
        // going around, a hand that stays longer changes nothing
        let i = run(true, 3.5, true);
        assert!(i["replans"].as_array().unwrap().is_empty(), "{i}");
        assert!(i["closest_m"].as_f64().unwrap() > 0.0, "{i}");
    }

    #[test]
    fn failures_say_what_is_in_the_way() {
        let a = arm();
        let tip = a.end_effector(&HOME).translation;
        let block = json!({"min": (tip - DVec3::splat(0.05)).to_array(), "max": (tip + DVec3::splat(0.05)).to_array()});
        let c = call(json!({"cmd": "check", "q": HOME, "boxes": [block]}));
        assert_eq!(c["colliding"], true, "{c}");
        assert!(
            c["contacts"]
                .as_array()
                .unwrap()
                .iter()
                .all(|x| x["obstacle"] == "box 0"),
            "{c}"
        );
        let mut start = HOME.to_vec();
        start[0] += 1.0;
        let r = call(json!({"cmd": "plan", "start": start, "goal": HOME, "boxes": [block]}));
        let e = r["error"].as_str().unwrap();
        assert!(
            e.starts_with("The goal collides: ") && e.contains("box 0"),
            "{r}"
        );
        let d = call(json!({"cmd": "diagnose", "start": start, "goal": HOME, "boxes": [block]}));
        assert!(!d["goal"].as_array().unwrap().is_empty(), "{d}");
        assert_eq!(d["summary"].as_str(), Some(e), "{d}");
    }

    #[test]
    fn hard_scenes_reach_their_poses_and_plan_between_them() {
        let init = call(json!({"cmd": "init"}));
        for name in ["cubbies"] {
            let s = init["scenes"]
                .as_array()
                .unwrap()
                .iter()
                .find(|s| s["name"] == name)
                .unwrap();
            let ik = |k: &Value| {
                call(
                    json!({"cmd": "ik", "pos": s["poses"][k.as_u64().unwrap() as usize],
                    "approach": s["approach"], "closing": s["closing"], "seed": HOME}),
                )["q"]
                    .clone()
            };
            let (start, goal) = (ik(&s["start"]), ik(&s["goal"]));
            assert!(start.is_array() && goal.is_array(), "{name}");
            for q in [&start, &goal] {
                let c = call(json!({"cmd": "check", "q": q, "boxes": s["boxes"]}));
                assert_eq!(c["colliding"], false, "{name}: {c}");
            }
            let p = call(json!({"cmd": "plan", "start": start, "goal": goal, "boxes": s["boxes"]}));
            assert!(p["q"].as_array().unwrap().len() > 5, "{name}: {p}");
        }
    }

    #[test]
    fn reaches_cubby_to_cubby_out_across_and_in() {
        let init = call(json!({"cmd": "init"}));
        let s = init["scenes"]
            .as_array()
            .unwrap()
            .iter()
            .find(|s| s["name"] == "cubbies")
            .unwrap();
        let a = arm();
        let start = call(
            json!({"cmd": "ik", "pos": s["poses"][0], "approach": s["approach"],
            "closing": s["closing"], "seed": HOME, "level_near": true}),
        )["q"]
            .clone();
        let goal = floats(&s["poses"][1]).unwrap();
        let r = call(
            json!({"cmd": "plan_reach", "start": start, "pos": s["poses"][1],
            "approach": s["approach"], "closing": s["closing"], "boxes": s["boxes"]}),
        );
        assert_eq!(r["info"]["proposer"], "out, across, in", "{}", r["info"]);
        let q: Vec<Vec<f64>> = serde_json::from_value(r["q"].clone()).unwrap();
        let end = a.end_effector(q.last().unwrap());
        assert!((end.translation - DVec3::from_slice(&goal)).length() < 2e-3);
        assert!(
            end.matrix3.z_axis.dot(DVec3::X) > 0.999,
            "the hand ends level"
        );
        // every sample clear of the cabinet, checked continuously between them
        let scene = boxes(&s["boxes"]).unwrap();
        let start: Vec<f64> = serde_json::from_value(start).unwrap();
        let p = static_problem(&a, &scene, start.clone(), start.clone());
        let mut prev = start;
        for b in &q {
            assert!(p.segment_is_clear(&prev, b, 0.0, 0.1));
            prev.clone_from(b);
        }
    }

    #[test]
    fn benchmark_queries_plan_and_check_clear() {
        let init = call(json!({"cmd": "init"}));
        let scenes = init["scenes"].as_array().unwrap();
        let mut blocked = 0;
        for (k, scene) in scenes.iter().enumerate() {
            let boxes = &scene["boxes"];
            for i in 0..8u64 {
                let seed = 100 * k as u64 + 2 * i;
                let pair = call(json!({"cmd": "bench_pair", "boxes": boxes, "seed": seed}));
                let r = call(json!({"cmd": "bench_plan", "start": pair["start"],
                    "goal": pair["goal"], "boxes": boxes, "seed": seed + 1}));
                assert!(r["waypoints"].is_array(), "{r}");
                blocked += usize::from(r["proposer"] != "direct_joint");
                let c = call(json!({"cmd": "path_clearance", "waypoints": r["waypoints"],
                    "boxes": boxes}));
                assert!(c["clearance_m"].as_f64().unwrap() > 0.0, "{c}");
                assert!(c["tool_path"].as_array().unwrap().len() >= 2);
            }
        }
        assert!(blocked > 0, "no query needed a search");
    }

    #[test]
    fn picks_and_places_a_box() {
        let table = json!([{ "min": [0.3, -0.8, -0.05], "max": [1.1, 0.8, 0.0] }]);
        let r = call(json!({
            "cmd": "pick_place", "q": HOME, "boxes": table,
            "object": { "shape": "box", "center": [0.55, -0.2, 0.03], "size": [0.05, 0.05, 0.06] },
            "place": [0.5, 0.25],
        }));
        assert!(r["segments"].is_array(), "{r}");
        let end = floats(&r["object_end"]).unwrap();
        assert!(
            (end[0] - 0.5).abs() < 0.01 && (end[1] - 0.25).abs() < 0.01,
            "{end:?}"
        );
        assert!((end[2] - 0.03).abs() < 0.01, "{end:?}");
    }

    #[test]
    fn picks_every_preset_that_fits_and_explains_the_rest() {
        let table = json!([{ "min": [0.3, -0.8, -0.05], "max": [1.1, 0.8, 0.0] }]);
        let fits = [
            ("box", [0.04, 0.12, 0.07], 0.3),
            ("cylinder", [0.066, 0.066, 0.10], 0.0),
            ("cylinder", [0.06, 0.06, 0.20], 0.0),
            ("sphere", [0.06, 0.06, 0.06], 0.0),
            ("box", [0.08, 0.03, 0.02], 0.7),
        ];
        for (shape, size, yaw) in fits {
            let r = call(json!({
                "cmd": "pick_place", "q": HOME, "boxes": table,
                "object": { "shape": shape, "center": [0.55, -0.2, size[2] / 2.0], "size": size, "yaw": yaw },
                "place": [0.5, 0.25],
            }));
            assert!(r["segments"].is_array(), "{shape} {size:?}: {r}");
            let end = floats(&r["object_end"]).unwrap();
            assert!((end[2] - size[2] / 2.0).abs() < 0.01, "{shape}: {end:?}");
        }
        let r = call(json!({
            "cmd": "pick_place", "q": HOME, "boxes": table,
            "object": { "shape": "box", "center": [0.55, -0.2, 0.05], "size": [0.1, 0.1, 0.1] },
            "place": [0.5, 0.25],
        }));
        assert!(r["error"].as_str().unwrap().contains("wider"), "{r}");
    }

    /// Plays a cloth plan through the simulator as the page does: the
    /// fingertips at the tool, closed below 12 mm.
    fn play_cloth(plan: &Value) -> bool {
        let arm = arm();
        let mut pinched = false;
        for seg in plan["segments"].as_array().unwrap() {
            let qs = seg["q"].as_array().unwrap();
            let o = floats(&seg["opening"]).unwrap();
            for (i, q) in qs.iter().enumerate() {
                let k = (i + 1) as f64 / qs.len() as f64;
                let opening = o[0] + (o[1] - o[0]) * k;
                let hand = arm.end_effector(&floats(q).unwrap());
                let (tip, c) = (hand.translation, hand.matrix3.x_axis);
                let p = cloth_step(
                    tip.x,
                    tip.y,
                    tip.z,
                    c.x,
                    c.y,
                    c.z,
                    i32::from(opening < 0.012),
                    DT,
                );
                pinched |= p >= 0;
            }
        }
        for _ in 0..90 {
            cloth_step(0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0, DT);
        }
        pinched
    }

    #[test]
    fn a_plan_from_a_planning_worker_plays_as_predicted() {
        let call = |r: Value| -> Value {
            let v: Value = serde_json::from_str(&handle(&r.to_string())).unwrap();
            assert!(v.get("error").is_none(), "{r}: {v}");
            v
        };
        call(json!({"cmd": "cloth_reset"}));
        assert!(play_cloth(&call(
            json!({"cmd": "cloth_plan", "kind": "crumple", "q": HOME})
        )));
        let cloth = call(json!({"cmd": "cloth_two_begin"}))["cloth"].clone();
        // a worker: another thread, its own planner
        let reply: Value = std::thread::spawn(move || {
            let r = json!({"cmd": "cloth_two_plan", "q": HOME, "q2": HOME, "way": 0,
                "export": true, "cloth": cloth});
            serde_json::from_str(&handle(&r.to_string())).unwrap()
        })
        .join()
        .unwrap();
        assert!(reply.get("plan").is_some(), "{}", reply["failed"]);
        // as the page itself would plan it
        let here = call(json!({"cmd": "cloth_two_plan", "q": HOME, "q2": HOME, "way": 0}));
        assert_eq!(here["predicted"], reply["predicted"], "{here}");
        call(json!({"cmd": "cloth_two_begin"}));
        // the page goes on simulating meanwhile
        for _ in 0..30 {
            cloth_step(0.3, 0.0, 0.6, 1.0, 0.0, 0.0, 0, CLOTH_DT);
        }
        call(json!({"cmd": "cloth_two_add", "plan": reply["plan"]}));
        let plan: Value = serde_json::from_str(&handle(
            &json!({"cmd": "cloth_two", "q": HOME, "q2": HOME}).to_string(),
        ))
        .unwrap();
        if plan.get("error").is_some() {
            // refused (no flatter): nothing to play
            return;
        }
        assert_eq!(plan["tried"], 1);
        let predicted = plan["predicted"].as_f64().unwrap();
        assert_eq!(predicted, reply["predicted"].as_f64().unwrap());
        let mut to = 0;
        while cloth_script_to(to) > 0 {
            to += 2;
        }
        for _ in 0..420 {
            cloth_step(0.3, 0.0, 0.6, 1.0, 0.0, 0.0, 0, CLOTH_DT);
        }
        let got = call(json!({"cmd": "cloth_state"}))["coverage"]
            .as_f64()
            .unwrap();
        assert!((got - predicted).abs() < 1e-9, "{got} vs {predicted}");
    }

    #[test]
    fn two_arms_turn_back_a_fold_as_predicted() {
        // a towel two arms laid with an edge folded back (the page's
        // choice for the fourth towel of the crumples measured)
        let (_, cloth) = crumples().into_iter().find(|(n, _)| n == "towel3").unwrap();
        let mut takes: Takes = Default::default();
        let laid = two_arm_plan(&cloth, [&HOME[..], &HOME[..]], 2, &mut takes)
            .unwrap()
            .after
            .unwrap();
        CLOTH.with(|c| c.borrow_mut().cloth = laid.clone());
        let plan = call(json!({"cmd": "cloth_flip", "q": HOME, "q2": HOME}));
        assert!(plan.get("error").is_none(), "{plan}");
        let (before, predicted) = (
            plan["before"].as_f64().unwrap(),
            plan["predicted"].as_f64().unwrap(),
        );
        assert_eq!(before, laid.coverage());
        assert!(predicted > before + 0.05, "{before} -> {predicted}");
        let mut to = 0;
        while cloth_script_to(to) > 0 {
            to += 2;
        }
        for _ in 0..420 {
            cloth_step(0.3, 0.0, 0.6, 1.0, 0.0, 0.0, 0, CLOTH_DT);
        }
        let got = call(json!({"cmd": "cloth_state"}))["coverage"]
            .as_f64()
            .unwrap();
        assert!((got - predicted).abs() < 1e-9, "{got} vs {predicted}");
    }

    #[test]
    fn a_plan_is_checked_against_what_the_cell_does_not_know() {
        let call = |r: Value| -> Value {
            let v: Value = serde_json::from_str(&handle(&r.to_string())).unwrap();
            assert!(v.get("error").is_none(), "{r}: {v}");
            v
        };
        call(json!({"cmd": "cloth_reset"}));
        assert!(play_cloth(&call(
            json!({"cmd": "cloth_plan", "kind": "crumple", "q": HOME})
        )));
        let plan = call(json!({"cmd": "cloth_two_plan", "q": HOME, "q2": HOME, "way": 0}));
        let t = std::time::Instant::now();
        for check in 0..CHECKS.len() {
            let r = call(
                json!({"cmd": "cloth_two_check", "q": HOME, "q2": HOME, "way": 0, "check": check}),
            );
            eprintln!("{} -> {}", plan["predicted"], r);
            let s = r["settled"].as_f64();
            assert!(
                r["failed"].is_string() || s.is_some_and(|s| (0.0..=1.01).contains(&s)),
                "{r}"
            );
        }
        eprintln!("checked in {:.1} s", t.elapsed().as_secs_f64());
    }

    #[test]
    fn two_arms_spread_a_crumpled_towel() {
        let call = |r: Value| -> Value {
            let v: Value = serde_json::from_str(&handle(&r.to_string())).unwrap();
            assert!(v.get("error").is_none(), "{r}: {v}");
            v
        };
        call(json!({"cmd": "cloth_reset"}));
        assert!(play_cloth(&call(
            json!({"cmd": "cloth_plan", "kind": "crumple", "q": HOME})
        )));
        let crumpled = call(json!({"cmd": "cloth_state"}))["coverage"]
            .as_f64()
            .unwrap();
        let t = std::time::Instant::now();
        let plan = call(json!({"cmd": "cloth_two", "q": HOME, "q2": HOME}));
        eprintln!(
            "two-handed plan in {:.1} s: {}",
            t.elapsed().as_secs_f64(),
            json!({"predicted": plan["predicted"], "gap": plan["arm_gap"], "limit_use": plan["limit_use"],
                "unpaced_s": plan["unpaced_s"], "duration_s": plan["duration_s"], "first": plan["first"]})
        );
        let predicted = plan["predicted"].as_f64().unwrap();
        // played as the arms can: a good deal flatter, if not always flat
        assert!(
            predicted > 0.7 && predicted > crumpled + 0.25,
            "{crumpled} -> {predicted}"
        );
        assert_eq!(plan["caught"].as_array().unwrap().len(), 3);
        assert!(plan["arm_gap"].as_f64().unwrap() > 0.0, "the arms touch");
        // each arm catches the cloth
        for k in [1, 2] {
            assert!(plan["caught"]
                .as_array()
                .unwrap()
                .iter()
                .any(|c| c["arm"] == k));
        }
        // both arms keep within the Panda's joint speed and acceleration
        // limits all the way, from rest to rest
        let l = cell_limits();
        for key in ["q", "q2"] {
            let qs: Vec<Vec<f64>> = plan["segments"]
                .as_array()
                .unwrap()
                .iter()
                .flat_map(|seg| seg[key].as_array().unwrap().iter())
                .map(|q| floats(q).unwrap())
                .collect();
            assert!(qs.iter().all(|q| q.len() == 7));
            let used = limit_use(&HOME, &qs, &l, DT);
            assert!(used <= 1.0 + 1e-6, "{key}: {used} of a limit");
        }
        // each sample names the frame the towel is at then, in order
        let f: Vec<u64> = plan["segments"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|seg| seg["f"].as_array())
            .flatten()
            .map(|x| x.as_u64().unwrap())
            .collect();
        assert!(f.windows(2).all(|w| w[0] <= w[1]));
        // the towel plays the script and ends where the plan said
        let n = CLOTH.with(|c| c.borrow().script.as_ref().unwrap().script.tips.len());
        assert_eq!(cloth_script_to(0), i32::try_from(n - 1).unwrap());
        let mut to = 0;
        while cloth_script_to(to) > 0 {
            to += 2;
        }
        assert_eq!(cloth_script_to(i32::MAX), -1);
        // and settles as predicted, the page simulating it on
        for _ in 0..240 {
            cloth_step(0.3, 0.0, 0.6, 1.0, 0.0, 0.0, 0, CLOTH_DT);
        }
        let got = call(json!({"cmd": "cloth_state"}))["coverage"]
            .as_f64()
            .unwrap();
        assert!((got - predicted).abs() < 1e-9, "{got} vs {predicted}");
    }

    #[test]
    fn cloth_actions_fold_and_crumple() {
        let call = |r: Value| -> Value {
            let v: Value = serde_json::from_str(&handle(&r.to_string())).unwrap();
            assert!(v.get("error").is_none(), "{r}: {v}");
            v
        };
        let coverage = || {
            call(json!({"cmd": "cloth_state"}))["coverage"]
                .as_f64()
                .unwrap()
        };
        for (kind, lo, hi) in [
            ("diagonal", 0.4, 0.65),
            ("corner", 0.75, 0.95),
            ("half", 0.45, 0.75),
            ("crumple", 0.0, 0.85),
        ] {
            call(json!({"cmd": "cloth_reset"}));
            let plan = call(json!({"cmd": "cloth_plan", "kind": kind, "q": HOME}));
            assert!(play_cloth(&plan), "{kind}: never pinched the cloth");
            let c = coverage();
            assert!((lo..hi).contains(&c), "{kind}: coverage {c}");
            let s = call(json!({"cmd": "cloth_state"}));
            assert!(s["max_stretch"].as_f64().unwrap() < 1.05, "{kind}: {s}");
        }
        // a click-chosen fold, then a second fold on top of the first
        call(json!({"cmd": "cloth_reset"}));
        let plan = call(json!({"cmd": "cloth_plan", "kind": "custom",
            "pick": [0.36, 0.0], "place": [0.62, 0.0], "q": HOME}));
        assert!(play_cloth(&plan));
        let once = coverage();
        let plan = call(json!({"cmd": "cloth_plan", "kind": "custom",
            "pick": [0.5, -0.14], "place": [0.5, 0.12], "q": HOME}));
        assert!(play_cloth(&plan));
        let twice = coverage();
        assert!(twice < once && once < 0.8, "coverage {once} then {twice}");
        // nothing to pinch off the towel
        let r: Value = serde_json::from_str(&handle(
            &json!({"cmd": "cloth_plan", "kind": "custom",
                "pick": [0.9, 0.4], "place": [0.5, 0.0], "q": HOME})
            .to_string(),
        ))
        .unwrap();
        assert!(r["error"].as_str().unwrap().contains("no cloth"));
    }

    #[test]
    fn spreading_undoes_a_fold_as_the_look_ahead_predicts() {
        let call = |r: Value| -> Value {
            let v: Value = serde_json::from_str(&handle(&r.to_string())).unwrap();
            assert!(v.get("error").is_none(), "{r}: {v}");
            v
        };
        call(json!({"cmd": "cloth_reset"}));
        assert!(play_cloth(&call(
            json!({"cmd": "cloth_plan", "kind": "diagonal", "q": HOME})
        )));
        let folded = call(json!({"cmd": "cloth_state"}))["coverage"]
            .as_f64()
            .unwrap();
        let mut now = folded;
        for _ in 0..4 {
            let offer = call(json!({"cmd": "cloth_spread"}));
            let n = offer["moves"].as_array().unwrap().len();
            if n == 0 {
                break;
            }
            let (best, predicted) = (0..n)
                .map(|i| {
                    let c = call(json!({"cmd": "cloth_rollout", "index": i}))["coverage"]
                        .as_f64()
                        .unwrap();
                    (i, c)
                })
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .unwrap();
            if predicted < now + 0.01 {
                break;
            }
            let plan =
                call(json!({"cmd": "cloth_plan", "kind": "spread", "index": best, "q": HOME}));
            for seg in plan["segments"].as_array().unwrap() {
                eprintln!(
                    "DBG {} {}",
                    seg["label"],
                    seg["q"].as_array().unwrap().len()
                );
            }
            assert!(play_cloth(&plan));
            now = call(json!({"cmd": "cloth_state"}))["coverage"]
                .as_f64()
                .unwrap();
            eprintln!("predicted {predicted:.2}, got {now:.2} ({n} tried)");
            assert!(
                (now - predicted).abs() < 0.08,
                "predicted {predicted}, got {now}"
            );
        }
        eprintln!("{folded:.2} -> {now:.2}");
        assert!(now > 0.85, "{folded} -> {now}");
    }

    #[test]
    fn every_material_folds_and_drops() {
        let call = |r: Value| -> Value {
            let v: Value = serde_json::from_str(&handle(&r.to_string())).unwrap();
            assert!(v.get("error").is_none(), "{r}: {v}");
            v
        };
        let list = call(json!({"cmd": "cloth_materials"}));
        let mut covers = Vec::new();
        for m in list.as_array().unwrap() {
            let name = m["name"].as_str().unwrap();
            for kind in ["diagonal", "half", "crumple"] {
                call(json!({"cmd": "cloth_reset", "material": name}));
                let plan = call(json!({"cmd": "cloth_plan", "kind": kind, "q": HOME}));
                assert!(play_cloth(&plan), "{name} {kind}: nothing pinched");
                let s = call(json!({"cmd": "cloth_state"}));
                let stretch = s["max_stretch"].as_f64().unwrap();
                // nothing is left held stretched (layer friction does not
                // grow with the cloth's own tension)
                assert!(stretch.is_finite() && stretch < 1.05, "{name} {kind}: {s}");
                covers.push((name.to_owned(), kind, s["coverage"].as_f64().unwrap()));
            }
        }
        eprintln!("{covers:.2?}");
        let cover = |n: &str, k: &str| covers.iter().find(|c| c.0 == n && c.1 == k).unwrap().2;
        // felt springs back open; the towel stays folded
        assert!(cover("felt", "diagonal") > 0.9 && cover("towel", "diagonal") < 0.65);
    }

    #[test]
    fn active_grasp_runs_to_a_lift() {
        call(json!({"cmd": "active_reset", "seed": 3}));
        let mut q = json!(HOME);
        for _ in 0..12 {
            let c = call(json!({"cmd": "active_choose"}));
            let r = call(json!({"cmd": "active_do", "action": c["action"], "q": q}));
            assert!(r["segments"].is_array(), "{r}");
            q = r["q"].clone();
            if r["state"]["lifted"].as_bool().unwrap() {
                return;
            }
        }
        panic!("not lifted in 12 actions");
    }
    /// Every one-arm move keeps to a real cell's pace: joints within the
    /// cell limits, fingertips within [`TIP_SPEED`], from rest to rest.
    #[test]
    fn one_arm_moves_keep_to_a_real_cells_pace() {
        let report = |name: &str, q0: &Value, segs: &Value| {
            let arm = arm();
            let mut prev = floats(q0).unwrap();
            let l = cell_limits();
            for s in segs.as_array().unwrap() {
                let qs: Vec<Vec<f64>> = s["q"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|q| floats(q).unwrap())
                    .collect();
                if qs.is_empty() {
                    continue;
                }
                let mut tip = 0.0_f64;
                let mut p = arm.end_effector(&prev).translation;
                for q in &qs {
                    let n = arm.end_effector(q).translation;
                    tip = tip.max(n.distance(p) / DT);
                    p = n;
                }
                let used = limit_use(&prev, &qs, &l, DT);
                let label = s["label"].as_str().unwrap_or("");
                assert!(
                    used <= 1.0 + 1e-6,
                    "{name}, {label}: {used} of a cell limit"
                );
                assert!(tip <= TIP_SPEED, "{name}, {label}: fingertips at {tip} m/s");
                prev = qs.last().unwrap().clone();
            }
        };
        let init = call(json!({"cmd": "init"}));
        let scene = &init["scenes"][1]["boxes"];
        let goal = call(json!({"cmd": "ik", "pos": [0.55, 0.3, 0.25], "yaw": 0.0, "seed": HOME}))
            ["q"]
            .clone();
        let plan = call(json!({"cmd": "plan", "start": HOME, "goal": goal, "boxes": scene}));
        report(
            "plan",
            &json!(HOME),
            &json!([{"label": "transit", "q": plan["q"]}]),
        );
        let table = json!([{ "min": [0.3, -0.8, -0.05], "max": [1.1, 0.8, 0.0] }]);
        let r = call(json!({
            "cmd": "pick_place", "q": HOME, "boxes": table,
            "object": { "shape": "box", "center": [0.55, -0.2, 0.03], "size": [0.05, 0.05, 0.06] },
            "place": [0.5, 0.25],
        }));
        report("pick", &json!(HOME), &r["segments"]);
        call(json!({"cmd": "active_reset", "seed": 3}));
        let mut q = json!(HOME);
        for _ in 0..12 {
            let c = call(json!({"cmd": "active_choose"}));
            let r = call(json!({"cmd": "active_do", "action": c["action"], "q": q}));
            report("active", &q, &r["segments"]);
            q = r["q"].clone();
            if r["state"]["lifted"].as_bool().unwrap() {
                break;
            }
        }
        call(json!({"cmd": "cloth_reset", "material": "towel"}));
        for kind in ["diagonal", "crumple"] {
            let r = call(json!({"cmd": "cloth_plan", "kind": kind, "q": HOME}));
            report(kind, &json!(HOME), &r["segments"]);
        }
    }
    /// Probe: one-arm spreading from several starts, predicted vs got.
    #[test]
    #[ignore]
    fn probe_spread() {
        let call = |r: Value| -> Value {
            let v: Value = serde_json::from_str(&handle(&r.to_string())).unwrap();
            assert!(v.get("error").is_none(), "{r}: {v}");
            v
        };
        let cover = || {
            call(json!({"cmd": "cloth_state"}))["coverage"]
                .as_f64()
                .unwrap()
        };
        let (mut errs, mut finals) = (Vec::new(), Vec::new());
        for start in ["diagonal", "corner", "half", "crumple"] {
            call(json!({"cmd": "cloth_reset"}));
            play_cloth(&call(
                json!({"cmd": "cloth_plan", "kind": start, "q": HOME}),
            ));
            let first = cover();
            let mut now = first;
            for _ in 0..4 {
                let n = call(json!({"cmd": "cloth_spread"}))["moves"]
                    .as_array()
                    .unwrap()
                    .len();
                let Some((best, predicted)) = (0..n)
                    .map(|i| {
                        (
                            i,
                            call(json!({"cmd": "cloth_rollout", "index": i}))["coverage"]
                                .as_f64()
                                .unwrap(),
                        )
                    })
                    .max_by(|a, b| a.1.total_cmp(&b.1))
                else {
                    break;
                };
                if predicted < now + 0.01 {
                    break;
                }
                play_cloth(&call(
                    json!({"cmd": "cloth_plan", "kind": "spread", "index": best, "q": HOME}),
                ));
                now = cover();
                errs.push(now - predicted);
            }
            eprintln!("{start:9} {first:.2} -> {now:.2}");
            finals.push(now);
        }
        let mae = errs.iter().map(|e: &f64| e.abs()).sum::<f64>() / errs.len().max(1) as f64;
        let worst = errs.iter().fold(0.0_f64, |a, e| a.max(e.abs()));
        let mean = finals.iter().sum::<f64>() / finals.len() as f64;
        eprintln!(
            "SUMMARY moves {} |pred-got| mean {mae:.3} worst {worst:.3} final mean {mean:.3}",
            errs.len()
        );
    }
    /// The 22 crumples of every material the README's tables use.
    fn crumples() -> Vec<(String, Cloth)> {
        let mut rng = SplitMix64::new(5);
        let mut cloths = Vec::new();
        for (m, trials) in [
            ("towel", 10),
            ("napkin", 4),
            ("scarf", 4),
            ("felt", 2),
            ("ribbon", 2),
        ] {
            for t in 0..trials {
                let _ = handle(&json!({"cmd": "cloth_reset", "material": m}).to_string());
                let c = CLOTH.with(|c| {
                    let c = &mut c.borrow_mut().cloth;
                    let n = c.positions().len();
                    for _ in 0..(1 + t % 2) {
                        let k = rng.uniform(0.0, n as f64 - 0.01) as usize;
                        let p = c.positions()[k];
                        if c.grasp_particle(0, k) {
                            let h = rng.uniform(0.2, 0.45);
                            for i in 1..=60 {
                                let s = f64::from(i) / 60.0;
                                c.step(1.0 / 60.0, p + DVec3::Z * h * s);
                            }
                            c.release();
                            for _ in 0..120 {
                                c.step(1.0 / 60.0, DVec3::ZERO);
                            }
                        }
                    }
                    c.clone()
                });
                cloths.push((format!("{m}{t}"), c));
            }
        }
        cloths
    }

    /// Probe: where a two-arm take loses flatness with the pads.
    #[test]
    #[ignore]
    fn probe_pad_loss() {
        let name = std::env::var("PICK").unwrap_or_else(|_| "towel0".into());
        let (_, cloth) = crumples().into_iter().find(|(n, _)| *n == name).unwrap();
        let q = [&HOME[..], &HOME[..]];
        for pads in [true] {
            AIR_PADS.set(pads);
            let mut takes: Takes = Default::default();
            let way = std::env::var("WAY")
                .ok()
                .and_then(|v| v.parse().ok())
                .unwrap_or(0);
            let p = two_arm_plan(&cloth, q, way, &mut takes).unwrap();
            let mut c = cloth.clone();
            c.release();
            let mut phase = 0;
            for f in 0..p.script.tips.len() {
                while phase < p.script.phases.len() && p.script.phases[phase].0 <= f {
                    let held: Vec<usize> = (0..2).map(|h| c.held_by(h).len()).collect();
                    eprintln!(
                        "PAD {pads} f{f} {:<28} coverage {:.3} held {held:?}",
                        p.script.phases[phase].1,
                        c.coverage()
                    );
                    phase += 1;
                }
                p.script.step(&mut c, f);
            }
            let fl = c.ground_z + 0.5 * c.thickness_m;
            let up = c
                .positions()
                .iter()
                .filter(|x| x.z > fl + 2.0 * c.thickness_m)
                .count();
            let nx = c.nx();
            for j in 0..c.positions().len() / nx {
                let row: String = (0..nx)
                    .map(|i| {
                        let z = c.positions()[j * nx + i].z - fl;
                        if z > 1.5 * c.thickness_m {
                            '#'
                        } else if z > 0.5 * c.thickness_m {
                            '+'
                        } else {
                            '.'
                        }
                    })
                    .collect();
                eprintln!("PAD {row}");
            }
            eprintln!(
                "PAD {pads} end coverage {:.3}, {up} of {} particles off the table; settled {:.3}",
                c.coverage(),
                c.positions().len(),
                p.settled
            );
        }
        AIR_PADS.set(true);
    }

    /// Probe: the first two ways on every crumple, with the pads, as
    /// printed lines (for comparing ways of laying the edge).
    #[test]
    #[ignore]
    fn probe_lay() {
        let only: Option<String> = std::env::var("PICK").ok();
        let ways: usize = std::env::var("WAYS").map_or(2, |w| w.parse().unwrap());
        let queue = std::sync::Mutex::new(
            crumples()
                .into_iter()
                .filter(|(n, _)| only.as_ref().is_none_or(|o| o.split(',').any(|x| x == n)))
                .collect::<Vec<_>>(),
        );
        std::thread::scope(|sc| {
            for _ in 0..4 {
                sc.spawn(|| loop {
                    let Some((name, cloth)) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    if cloth.coverage() >= ALREADY_FLAT {
                        continue;
                    }
                    let q = [&HOME[..], &HOME[..]];
                    let mut takes: Takes = Default::default();
                    let ways: Vec<Value> = (0..ways)
                        .map(|way| {
                            two_arm_plan(&cloth, q, way, &mut takes).map_or(json!(null), |p| {
                                json!({"settled": p.settled, "gap": p.gap, "limit_use": p.limit_use})
                            })
                        })
                        .collect();
                    println!("{}", json!({"name": name, "before": cloth.coverage(), "ways": ways}));
                });
            }
        });
    }

    /// Probe: two-arm catches with the pads against at one particle.
    #[test]
    #[ignore]
    fn probe_air_pads() {
        let queue = std::sync::Mutex::new(crumples());
        std::thread::scope(|sc| {
            for _ in 0..4 {
                sc.spawn(|| loop {
                    let Some((name, cloth)) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    if cloth.coverage() >= ALREADY_FLAT {
                        continue;
                    }
                    let q = [&HOME[..], &HOME[..]];
                    let mut row = Vec::new();
                    for pads in [true, false] {
                        AIR_PADS.set(pads);
                        let mut takes: Takes = Default::default();
                        for way in 0..2 {
                            row.push(two_arm_plan(&cloth, q, way, &mut takes).map_or(
                                json!(null),
                                |p| json!({"settled": p.settled, "gap": p.gap}),
                            ));
                        }
                    }
                    println!("{}", json!({"name": name, "before": cloth.coverage(), "pads": [row[0], row[1]], "point": [row[2], row[3]]}));
                });
            }
        });
    }

    /// Probe: where the arms come closest, way by way, on crumple `PICK`.
    #[test]
    #[ignore]
    fn probe_where_arms_meet() {
        let name = std::env::var("PICK").unwrap_or_else(|_| "towel6".into());
        let (_, cloth) = crumples().into_iter().find(|(n, _)| *n == name).unwrap();
        let (a, b) = (arm(), arm2());
        let q = [&HOME[..], &HOME[..]];
        let mut takes: Takes = Default::default();
        for way in 0..WAYS {
            let p = match two_arm_plan(&cloth, q, way, &mut takes) {
                Ok(p) => p,
                Err(e) => {
                    eprintln!("MEET way {way}: {e}");
                    continue;
                }
            };
            let gaps = |x: &[Vec<f64>], y: &[Vec<f64>]| -> Vec<f64> {
                x.iter().zip(y).map(|(u, v)| a.gap_to(u, &b, v)).collect()
            };
            let g = gaps(&p.paths[0], &p.paths[1]);
            let (j, gmin) = g
                .iter()
                .copied()
                .enumerate()
                .min_by(|x, y| x.1.total_cmp(&y.1))
                .unwrap();
            let f = p.frames[j];
            let phase = p
                .script
                .phases
                .iter()
                .rev()
                .find(|ph| ph.0 <= f)
                .map_or("", |ph| ph.1.as_str());
            let close = g.iter().filter(|&&x| x < CLEAR_M).count();
            let ta = a.end_effector(&p.paths[0][j]).translation;
            let tb = b.end_effector(&p.paths[1][j]).translation;
            let fr = |q: &[f64], c: &robot_manipulation::SerialChain| -> Vec<String> {
                c.link_frames(q)
                    .iter()
                    .map(|f| format!("{:.2}", f.translation))
                    .collect()
            };
            eprintln!(
                "MEET   tips {ta:.3} {tb:.3}\nMEET   A {:?}\nMEET   B {:?}",
                fr(&p.paths[0][j], &a),
                fr(&p.paths[1][j], &b)
            );
            let tg = gaps(&p.turn[0], &p.turn[1])
                .into_iter()
                .fold(f64::INFINITY, f64::min);
            let hg = gaps(&p.home[0], &p.home[1])
                .into_iter()
                .fold(f64::INFINITY, f64::min);
            eprintln!("MEET way {way}: settled {:.2} gap {:.4}; move min {gmin:.4} at sample {j}/{} ({phase}), {close} samples under 1 cm; turn {tg:.4}; home {hg:.4}",
                p.settled, p.gap, g.len());
        }
    }

    /// Probe: would choosing among the ways by [`CHECKS`] do better on
    /// deviations the checks never try? Prints one JSON line per crumple.
    #[test]
    #[ignore]
    fn probe_choose_by_check() {
        const HELD_OUT: [(f64, [f64; 2]); 4] = [
            (0.7, [0.0, 0.0]),
            (1.3, [0.0, 0.0]),
            (1.0, [-0.01, 0.0]),
            (1.0, [0.0, -0.01]),
        ];
        let cloths = crumples();
        let only: Option<String> = std::env::var("PICK").ok();
        let cloths: Vec<_> = cloths
            .into_iter()
            .filter(|(n, _)| only.as_ref().is_none_or(|o| o.split(',').any(|x| x == n)))
            .collect();
        let queue = std::sync::Mutex::new(cloths);
        std::thread::scope(|sc| {
            for _ in 0..4 {
                sc.spawn(|| loop {
                    let Some((name, cloth)) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    if cloth.coverage() >= ALREADY_FLAT {
                        println!("{}", json!({"name": name, "flat": true}));
                        continue;
                    }
                    let q = [&HOME[..], &HOME[..]];
                    let mut takes: Takes = Default::default();
                    let mut ways = Vec::new();
                    let mut found = false;
                    for way in 0..WAYS {
                        if way == FIRST_WAYS && found && std::env::var("ALL8").is_err() {
                            break;
                        }
                        let Ok(p) = two_arm_plan(&cloth, q, way, &mut takes) else {
                            ways.push(json!(null));
                            continue;
                        };
                        found |= super::usable(&p, cloth.coverage());
                        let usable = p.limit_use <= 1.0 + 1e-6 && p.gap >= CLEAR_M;
                        let (mut checks, mut held) = (Vec::new(), Vec::new());
                        if usable {
                            for k in 0..CHECKS.len() {
                                checks.push(
                                    two_arm_check(&cloth, q, way, p.fresh_take, &mut takes, k)
                                        .unwrap_or(0.0),
                                );
                            }
                            for (f, off) in HELD_OUT {
                                held.push(
                                    two_arm_replay(
                                        &cloth,
                                        q,
                                        way,
                                        p.fresh_take,
                                        &mut takes,
                                        f,
                                        off,
                                    )
                                    .map_or(0.0, |p| p.settled),
                                );
                            }
                        }
                        ways.push(json!({"settled": p.settled, "gap": p.gap,
                            "duration_s": p.script.duration(), "fresh": p.fresh_take,
                            "limit_use": p.limit_use, "usable": usable,
                            "enough": good_enough(&p), "checks": checks, "held": held}));
                    }
                    println!(
                        "{}",
                        json!({"name": name, "before": cloth.coverage(), "ways": ways})
                    );
                });
            }
        });
    }
    /// Probe: the two-arm plan the page chooses, then up to `PASSES`
    /// one-arm spreading moves as the page's "flat" button does them (each
    /// chosen on the cloth as it is then), on the plan's own cloth and on
    /// the held-out cells it might really be.
    #[test]
    #[ignore]
    fn probe_spread_after_two() {
        const HELD_OUT: [(f64, [f64; 2]); 4] = [
            (0.7, [0.0, 0.0]),
            (1.3, [0.0, 0.0]),
            (1.0, [-0.01, 0.0]),
            (1.0, [0.0, -0.01]),
        ];
        let passes: usize = std::env::var("PASSES").map_or(3, |p| p.parse().unwrap());
        let call = |r: Value| -> Value { serde_json::from_str(&handle(&r.to_string())).unwrap() };
        // spreading passes on `cloth`, as the page plays them
        let spread = |cloth: &Cloth| -> Vec<f64> {
            CLOTH.with(|c| c.borrow_mut().cloth = cloth.clone());
            let mut got = vec![cloth.coverage()];
            for _ in 0..passes {
                let offer = call(json!({"cmd": "cloth_spread"}));
                let n = offer["moves"].as_array().map_or(0, Vec::len);
                let now = offer["coverage"].as_f64().unwrap();
                let tried: Vec<f64> = (0..n)
                    .map(|i| {
                        call(json!({"cmd": "cloth_rollout", "index": i}))["coverage"]
                            .as_f64()
                            .unwrap()
                    })
                    .collect();
                let Some(best) = (0..n).max_by(|&a, &b| tried[a].total_cmp(&tried[b])) else {
                    break;
                };
                if std::env::var("DEBUG").is_ok() {
                    eprintln!("SPREAD {n} moves, now {now:.3}, best {:.3}", tried[best]);
                }
                if tried[best] < now + 0.01 {
                    break;
                }
                let plan =
                    call(json!({"cmd": "cloth_plan", "kind": "spread", "index": best, "q": HOME}));
                if plan.get("error").is_some() {
                    if std::env::var("DEBUG").is_ok() {
                        eprintln!("SPREAD plan: {plan}");
                    }
                    break;
                }
                play_cloth(&plan);
                let rested = CLOTH.with(|c| settled(&c.borrow().cloth));
                got.push(rested.coverage());
                CLOTH.with(|c| c.borrow_mut().cloth = rested);
            }
            got
        };
        let score = |p: &TwoArmPlan| {
            if p.limit_use > 1.0 + 1e-6 {
                p.gap.min(0.0) - 1.0
            } else if p.gap >= CLEAR_M {
                1.0 + p.settled + 0.2 * p.gap.min(0.05)
            } else {
                p.gap
            }
        };
        let only: Option<String> = std::env::var("PICK").ok();
        let cloths: Vec<_> = crumples()
            .into_iter()
            .filter(|(n, _)| only.as_ref().is_none_or(|o| o.split(',').any(|x| x == n)))
            .collect();
        let queue = std::sync::Mutex::new(cloths);
        std::thread::scope(|sc| {
            for _ in 0..4 {
                sc.spawn(|| loop {
                    let Some((name, cloth)) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    if cloth.coverage() >= ALREADY_FLAT {
                        continue;
                    }
                    let before = cloth.coverage();
                    let q = [&HOME[..], &HOME[..]];
                    let mut takes: Takes = Default::default();
                    // the page's rounds: ways 0-1, then 2-3 unless one was
                    // enough, then 4-7 in pairs unless one was usable
                    let mut plans: Vec<TwoArmPlan> = Vec::new();
                    for round in [0..2, 2..4, 4..6, 6..8] {
                        if round.start == FIRST_WAYS && plans.iter().any(|p| usable(p, before)) {
                            break;
                        }
                        let mut enough = false;
                        for way in round {
                            if let Ok(p) = two_arm_plan(&cloth, q, way, &mut takes) {
                                enough |= good_enough(&p);
                                plans.push(p);
                            }
                        }
                        if enough {
                            break;
                        }
                    }
                    let Some(p) = plans
                        .into_iter()
                        .max_by(|a, b| score(a).total_cmp(&score(b)))
                    else {
                        continue;
                    };
                    if p.gap <= 0.0 || p.limit_use > 1.0 + 1e-6 || p.settled <= before {
                        println!("{}", json!({"name": name, "refused": true}));
                        continue;
                    }
                    if std::env::var("FLIP").is_ok() {
                        // the fold turned back, planned on the cloth as it
                        // then lies (each cell's own) and played on it
                        let flip = |seen: &Cloth, real: &Cloth| -> Value {
                            match two_arm_flip(seen, real, q) {
                                Ok((f, got)) => json!({"settled": f.settled,
                                    "got": got.map_or(0.0, |c| c.coverage()),
                                    "gap": f.gap, "s": f.script.duration()}),
                                Err(e) => json!({"error": e}),
                            }
                        };
                        let a = p.after.clone().unwrap();
                        let held: Vec<Value> = HELD_OUT
                            .iter()
                            .map(|&(f, off)| {
                                match two_arm_replay(
                                    &cloth,
                                    q,
                                    p.way,
                                    p.fresh_take,
                                    &mut takes,
                                    f,
                                    off,
                                )
                                .ok()
                                .and_then(|r| r.after)
                                {
                                    Some(h) => {
                                        // seen as it lies, the table's friction not known
                                        let mut seen = h.clone();
                                        seen.friction = cloth.friction;
                                        json!({"lay": h.coverage(), "flip": flip(&seen, &h)})
                                    }
                                    None => json!(null),
                                }
                            })
                            .collect();
                        println!(
                            "{}",
                            json!({"name": name, "before": before, "way": p.way,
                                "lay": a.coverage(), "flip": flip(&a, &a), "held": held})
                        );
                        continue;
                    }
                    let nominal = spread(p.after.as_ref().unwrap());
                    let held: Vec<Vec<f64>> = HELD_OUT
                        .iter()
                        .map(|&(f, off)| {
                            two_arm_replay(&cloth, q, p.way, p.fresh_take, &mut takes, f, off)
                                .ok()
                                .and_then(|r| r.after)
                                .map_or(vec![0.0], |a| spread(&a))
                        })
                        .collect();
                    println!(
                        "{}",
                        json!({"name": name, "before": before, "way": p.way,
                            "nominal": nominal, "held": held})
                    );
                });
            }
        });
    }
    /// Probe: the page's two-arm spread, the fold turned back, then while
    /// the cloth lies under `RETRY` flat (at most `TRIES` more times) the
    /// spread planned again on the cloth as it then lies, and its fold;
    /// on the plan's own cloth and on the held-out cells, each planned on
    /// as seen, its table's friction not known, and played on as it is.
    #[test]
    #[ignore]
    fn probe_retry() {
        const HELD_OUT: [(f64, [f64; 2]); 4] = [
            (0.7, [0.0, 0.0]),
            (1.3, [0.0, 0.0]),
            (1.0, [-0.01, 0.0]),
            (1.0, [0.0, -0.01]),
        ];
        // the frictions the cell weighs (times the one it planned with),
        // none of them a held-out cell's own
        const FRICTIONS: [f64; 5] = [0.5, 0.75, 1.0, 1.25, 1.5];
        let retry: f64 = std::env::var("RETRY").map_or(0.9, |p| p.parse().unwrap());
        let tries: usize = std::env::var("TRIES").map_or(1, |p| p.parse().unwrap());
        let q = [&HOME[..], &HOME[..]];
        let score = |p: &TwoArmPlan| {
            if p.limit_use > 1.0 + 1e-6 {
                p.gap.min(0.0) - 1.0
            } else if p.gap >= CLEAR_M {
                1.0 + p.settled + 0.2 * p.gap.min(0.05)
            } else {
                p.gap
            }
        };
        // the page's choice of two-arm plan on `cloth`, if it would do one
        let choose = |cloth: &Cloth, takes: &mut Takes| -> Option<TwoArmPlan> {
            let before = cloth.coverage();
            if before >= ALREADY_FLAT {
                return None;
            }
            let mut plans: Vec<TwoArmPlan> = Vec::new();
            for round in [0..2, 2..4, 4..6, 6..8] {
                if round.start == FIRST_WAYS && plans.iter().any(|p| usable(p, before)) {
                    break;
                }
                let mut enough = false;
                for way in round {
                    let t0 = std::time::Instant::now();
                    let got = two_arm_plan(cloth, q, way, takes);
                    if std::env::var("DEBUG").is_ok() {
                        eprintln!(
                            "WAY {way} {:.0} s: {}",
                            t0.elapsed().as_secs_f64(),
                            got.as_ref().map_or_else(
                                |e| e.clone(),
                                |p| format!("{:.3} over {:.0} s", p.settled, p.script.duration())
                            )
                        );
                    }
                    if let Ok(p) = got {
                        enough |= good_enough(&p);
                        plans.push(p);
                    }
                }
                if enough {
                    break;
                }
            }
            let p = plans
                .into_iter()
                .max_by(|a, b| score(a).total_cmp(&score(b)))?;
            (p.gap > 0.0 && p.limit_use <= 1.0 + 1e-6 && p.settled > before).then_some(p)
        };
        let only: Option<String> = std::env::var("PICK").ok();
        let cloths: Vec<_> = crumples()
            .into_iter()
            .filter(|(n, _)| only.as_ref().is_none_or(|o| o.split(',').any(|x| x == n)))
            .collect();
        let queue = std::sync::Mutex::new(cloths);
        std::thread::scope(|sc| {
            for _ in 0..4 {
                sc.spawn(|| loop {
                    let Some((name, cloth)) = queue.lock().unwrap().pop() else {
                        break;
                    };
                    if cloth.coverage() >= ALREADY_FLAT {
                        continue;
                    }
                    let mu = cloth.friction;
                    // the cloth as the cell sees it, the table's friction
                    // as it believes it (times `est`)
                    let seen = |real: &Cloth, est: f64| {
                        let mut c = real.clone();
                        c.friction = mu * est;
                        c
                    };
                    // the fold turned back, if predicted to help
                    let flip = |real: Cloth, est: f64, log: &mut Vec<f64>| -> Cloth {
                        let s = seen(&real, est);
                        let out = if real.friction == s.friction {
                            two_arm_flip(&s, &s, q)
                        } else {
                            two_arm_flip(&s, &real, q)
                        };
                        match out {
                            Ok((p, Some(got))) if p.settled >= s.coverage() + FLIP_GAIN => {
                                log.push(got.coverage());
                                got
                            }
                            _ => real,
                        }
                    };
                    // spread again on the cloth as it lies, played on it
                    let again = |real: Cloth, est: f64, log: &mut Vec<f64>| -> Cloth {
                        let s = seen(&real, est);
                        let mut takes: Takes = Default::default();
                        let Some(p) = choose(&s, &mut takes) else {
                            return real;
                        };
                        let got = if real.friction == s.friction {
                            p.after
                        } else {
                            let f = real.friction / s.friction;
                            two_arm_replay(&s, q, p.way, p.fresh_take, &mut takes, f, [0.0; 2])
                                .ok()
                                .and_then(|r| r.after)
                        };
                        match got {
                            Some(c) => {
                                log.push(-c.coverage());
                                flip(c, est, log)
                            }
                            None => real,
                        }
                    };
                    let mut takes: Takes = Default::default();
                    let Some(p) = choose(&cloth, &mut takes) else {
                        println!("{}", json!({"name": name, "refused": true}));
                        continue;
                    };
                    // the table's friction as the cloth the first spread left
                    // shows it (`ESTIMATE`): the first spread played again
                    // at each of `FRICTIONS` times the friction planned
                    // with, the one that leaves the cloth nearest where it
                    // lies (mean particle distance)
                    let estimate = std::env::var("ESTIMATE").is_ok();
                    // (where `LAID` is set, as the cloth lay laid, the
                    // hands about to let go: after it was drawn over the
                    // table, before it fell as it would)
                    let at_laid = std::env::var("LAID").is_ok();
                    let shot = |r: TwoArmPlan| if at_laid { r.laid } else { r.after };
                    let candidates: Vec<(f64, Cloth)> = if estimate {
                        FRICTIONS
                            .iter()
                            .filter_map(|&f| {
                                two_arm_replay(
                                    &cloth,
                                    q,
                                    p.way,
                                    p.fresh_take,
                                    &mut takes,
                                    f,
                                    [0.0; 2],
                                )
                                .ok()
                                .and_then(shot)
                                .map(|c| (f, c))
                            })
                            .collect()
                    } else {
                        Vec::new()
                    };
                    let judge = |lies: &Cloth| -> f64 {
                        let off = |c: &Cloth| {
                            c.positions()
                                .iter()
                                .zip(lies.positions())
                                .map(|(a, b)| a.distance(*b))
                                .sum::<f64>()
                        };
                        candidates
                            .iter()
                            .min_by(|a, b| off(&a.1).total_cmp(&off(&b.1)))
                            .map_or(1.0, |c| c.0)
                    };
                    // the log: each spread's coverage negated, each fold's,
                    // and last the friction estimated
                    let run_at = |first: Cloth, est: f64| -> Vec<f64> {
                        let mut log = vec![-first.coverage()];
                        let mut c = flip(first, est, &mut log);
                        for _ in 0..tries {
                            if c.coverage() >= retry {
                                break;
                            }
                            c = again(c, est, &mut log);
                        }
                        log.push(c.coverage());
                        if estimate {
                            log.push(1000.0 + est);
                        }
                        log
                    };
                    // the friction felt after the first spread
                    // (`FEEL_AFTER`): one hand drags the highest point 3 cm
                    // along x and lets go; the cloth as it then lies against
                    // that drag simulated from how it lay before, at each of
                    // `FRICTIONS`
                    let drag = |c: &Cloth| -> Cloth {
                        let mut c = c.clone();
                        let top = (0..c.positions().len())
                            .max_by(|&a, &b| c.positions()[a].z.total_cmp(&c.positions()[b].z))
                            .unwrap();
                        let p0 = c.positions()[top];
                        c.grasp_particle(0, top);
                        for i in 1..=90 {
                            c.step(CLOTH_DT, p0 + DVec3::X * (0.03 * f64::from(i) / 90.0));
                        }
                        c.release();
                        for _ in 0..30 {
                            c.step(CLOTH_DT, DVec3::Z);
                        }
                        settled(&c)
                    };
                    let feel_after = std::env::var("FEEL_AFTER").is_ok();
                    let run = |first: Cloth, seen_laid: Option<Cloth>| -> Vec<f64> {
                        if feel_after {
                            let felt = drag(&first);
                            let d = |f: f64| {
                                let mut c = first.clone();
                                c.friction = mu * f;
                                drag(&c)
                                    .positions()
                                    .iter()
                                    .zip(felt.positions())
                                    .map(|(a, b)| a.distance(*b))
                                    .sum::<f64>()
                            };
                            let est = if std::env::var("FEEL_IGNORE").is_ok() {
                                1.0
                            } else {
                                FRICTIONS
                                    .iter()
                                    .copied()
                                    .min_by(|&a, &b| d(a).total_cmp(&d(b)))
                                    .unwrap()
                            };
                            let mut log = run_at(felt, est);
                            log.insert(0, -first.coverage());
                            log.push(1000.0 + est);
                            return log;
                        }
                        let est = judge(seen_laid.as_ref().unwrap_or(&first));
                        run_at(first, est)
                    };
                    // only the cells `CELLS` names (n: the plan's own; 0-3
                    // the held-out), where it does
                    let cells = std::env::var("CELLS").ok();
                    let wanted =
                        |c: &str| cells.as_ref().is_none_or(|w| w.split(',').any(|x| x == c));
                    let feel_mode = std::env::var("FEEL").is_ok();
                    let nominal = if wanted("n") && !feel_mode {
                        let laid = if at_laid { p.laid.clone() } else { None };
                        run(p.after.clone().unwrap(), laid)
                    } else {
                        Vec::new()
                    };
                    let held: Vec<Vec<f64>> = HELD_OUT
                        .iter()
                        .enumerate()
                        .map(|(k, &(f, off))| {
                            if !wanted(&k.to_string()) || feel_mode {
                                return Vec::new();
                            }
                            two_arm_replay(&cloth, q, p.way, p.fresh_take, &mut takes, f, off)
                                .ok()
                                .and_then(|r| {
                                    let laid = if at_laid { r.laid } else { None };
                                    r.after.map(|a| run(a, laid))
                                })
                                .unwrap_or(vec![0.0])
                        })
                        .collect();
                    if std::env::var("FEEL").is_ok() {
                        // the friction felt first (`FEEL`): one hand drags
                        // the highest point 3 cm along x over the table and
                        // lets go, the cloth seen as it then lies (where it
                        // was seen 1 cm off, still so) against the drag
                        // simulated at each of `FRICTIONS`; everything after
                        // planned at the nearest, played at the true one
                        let feel = |c: &Cloth| -> Cloth {
                            let mut c = c.clone();
                            let top = (0..c.positions().len())
                                .max_by(|&a, &b| c.positions()[a].z.total_cmp(&c.positions()[b].z))
                                .unwrap();
                            let p0 = c.positions()[top];
                            c.grasp_particle(0, top);
                            for i in 1..=90 {
                                c.step(CLOTH_DT, p0 + DVec3::X * (0.03 * f64::from(i) / 90.0));
                            }
                            c.release();
                            for _ in 0..30 {
                                c.step(CLOTH_DT, DVec3::Z);
                            }
                            c
                        };
                        let felt: Vec<(f64, Cloth)> = FRICTIONS
                            .iter()
                            .map(|&f| {
                                let mut c = cloth.clone();
                                c.friction = mu * f;
                                (f, feel(&c))
                            })
                            .collect();
                        let cell = |f: f64, off: [f64; 2]| -> Vec<f64> {
                            let shift = DVec3::new(off[0], off[1], 0.0);
                            let mut real = cloth.clone();
                            real.friction = mu * f;
                            real.shift(shift);
                            let real = feel(&real);
                            let mut seen = real.clone();
                            seen.shift(-shift);
                            let d = |c: &Cloth| {
                                c.positions()
                                    .iter()
                                    .zip(seen.positions())
                                    .map(|(a, b)| a.distance(*b))
                                    .sum::<f64>()
                            };
                            // (`FEEL_IGNORE`: felt, but planned as before)
                            let est = if std::env::var("FEEL_IGNORE").is_ok() {
                                1.0
                            } else {
                                felt.iter()
                                    .min_by(|a, b| d(&a.1).total_cmp(&d(&b.1)))
                                    .unwrap()
                                    .0
                            };
                            seen.friction = mu * est;
                            let mut takes: Takes = Default::default();
                            let Some(p) = choose(&seen, &mut takes) else {
                                return vec![real.coverage(), 1000.0 + est];
                            };
                            let after = if real.friction == seen.friction && off == [0.0; 2] {
                                p.after
                            } else {
                                let k = real.friction / seen.friction;
                                two_arm_replay(&seen, q, p.way, p.fresh_take, &mut takes, k, off)
                                    .ok()
                                    .and_then(|r| r.after)
                            };
                            let mut log = after.map_or(vec![0.0], |a| run_at(a, est));
                            if !estimate {
                                log.push(1000.0 + est);
                            }
                            log
                        };
                        let nominal = if wanted("n") {
                            cell(1.0, [0.0; 2])
                        } else {
                            Vec::new()
                        };
                        let held: Vec<Vec<f64>> = HELD_OUT
                            .iter()
                            .enumerate()
                            .map(|(k, &(f, off))| {
                                if wanted(&k.to_string()) {
                                    cell(f, off)
                                } else {
                                    Vec::new()
                                }
                            })
                            .collect();
                        println!(
                            "{}",
                            json!({"name": name, "nominal": nominal, "held": held})
                        );
                        continue;
                    }
                    println!(
                        "{}",
                        json!({"name": name, "way": p.way, "nominal": nominal, "held": held})
                    );
                });
            }
        });
    }
    /// Probe: whether a short drag tells the table's friction: one hand
    /// catches the cloth's highest point, drags it `FEEL_CM` cm along x
    /// at 2 cm a second just over the table and lets go; the cloth played
    /// at each held-out friction and judged against the cloth played at
    /// each candidate (mean particle distance, nearest).
    #[test]
    #[ignore]
    fn probe_feel() {
        let cm: f64 = std::env::var("FEEL_CM").map_or(5.0, |v| v.parse().unwrap());
        let feel = |c: &Cloth| -> Cloth {
            let mut c = c.clone();
            let top = (0..c.positions().len())
                .max_by(|&a, &b| c.positions()[a].z.total_cmp(&c.positions()[b].z))
                .unwrap();
            let p0 = c.positions()[top];
            c.grasp_particle(0, top);
            let n = (cm / 2.0 * 60.0) as usize;
            for i in 1..=n {
                let tip = p0 + DVec3::X * (0.01 * cm * i as f64 / n as f64);
                c.step(CLOTH_DT, tip);
            }
            c.release();
            for _ in 0..30 {
                c.step(CLOTH_DT, DVec3::Z);
            }
            c
        };
        const FRICTIONS: [f64; 5] = [0.5, 0.75, 1.0, 1.25, 1.5];
        let (mut right, mut all) = (0, 0);
        for (name, cloth) in crumples() {
            if cloth.coverage() >= ALREADY_FLAT {
                continue;
            }
            let at = |f: f64| {
                let mut c = cloth.clone();
                c.friction *= f;
                feel(&c)
            };
            let cands: Vec<(f64, Cloth)> = FRICTIONS.iter().map(|&f| (f, at(f))).collect();
            let mut line = format!("FEEL {name:8}");
            let noise: f64 = std::env::var("NOISE_MM").map_or(0.0, |v| v.parse().unwrap()) * 1e-3;
            let mut rng = SplitMix64::new(name.len() as u64 * 7919);
            for truth in [0.7, 1.0, 1.3] {
                // seen with each coordinate off by up to `NOISE_MM`, uniform
                let seen: Vec<DVec3> = at(truth)
                    .positions()
                    .iter()
                    .map(|p| {
                        *p + DVec3::new(
                            rng.uniform(-noise, noise),
                            rng.uniform(-noise, noise),
                            rng.uniform(-noise, noise),
                        )
                    })
                    .collect();
                let off = |c: &Cloth| {
                    c.positions()
                        .iter()
                        .zip(&seen)
                        .map(|(a, b)| a.distance(*b))
                        .sum::<f64>()
                        / c.positions().len() as f64
                };
                let (best, d) = cands
                    .iter()
                    .map(|(f, c)| (*f, off(c)))
                    .min_by(|a, b| a.1.total_cmp(&b.1))
                    .unwrap();
                let ok = (best - truth).abs() < 0.2;
                right += usize::from(ok);
                all += 1;
                line += &format!("  {truth}->{best} ({:.1} mm)", 1e3 * d);
            }
            eprintln!("{line}");
        }
        eprintln!("FEEL {right} of {all} within 0.2");
    }
    /// Probe: how the page leaves each `PICK` crumple (its two-arm
    /// spread and the fold), as a map of the grid: `.` on the table, `+`
    /// one layer up, `#` higher.
    #[test]
    #[ignore]
    fn probe_final_map() {
        let q = [&HOME[..], &HOME[..]];
        let only = std::env::var("PICK").unwrap();
        for (name, cloth) in crumples()
            .into_iter()
            .filter(|(n, _)| only.split(',').any(|x| x == n))
        {
            let way: usize = std::env::var("WAY").map_or(0, |w| w.parse().unwrap());
            let mut takes: Takes = Default::default();
            let p = two_arm_plan(&cloth, q, way, &mut takes).unwrap();
            let mut c = p.after.clone().unwrap();
            eprintln!("MAP {name} way {way}: laid {:.3}", c.coverage());
            if let Ok((f, Some(got))) = two_arm_flip(&c, &c, q) {
                eprintln!("MAP fold predicted {:.3}", f.settled);
                if f.settled >= c.coverage() + FLIP_GAIN {
                    c = got;
                }
            }
            let fl = c.ground_z + 0.5 * c.thickness_m;
            let nx = c.nx();
            for j in 0..c.positions().len() / nx {
                let row: String = (0..nx)
                    .map(|i| {
                        let z = c.positions()[j * nx + i].z - fl;
                        if z > 1.5 * c.thickness_m {
                            '#'
                        } else if z > 0.5 * c.thickness_m {
                            '+'
                        } else {
                            '.'
                        }
                    })
                    .collect();
                let x: Vec<String> = [0, nx - 1]
                    .iter()
                    .map(|&i| {
                        let p = c.positions()[j * nx + i];
                        format!("({:+.3},{:+.3})", p.x, p.y)
                    })
                    .collect();
                eprintln!("MAP {j:2} {row} {}", x.join(" "));
            }
            eprintln!("MAP end {:.3}", c.coverage());
        }
    }
    /// Probe: the stretch each material ends with, and 10 s later.
    #[test]
    #[ignore]
    fn probe_stretch() {
        let call = |r: Value| -> Value { serde_json::from_str(&handle(&r.to_string())).unwrap() };
        let list = call(json!({"cmd": "cloth_materials"}));
        for m in list.as_array().unwrap() {
            let name = m["name"].as_str().unwrap();
            for kind in ["diagonal", "half", "crumple"] {
                call(json!({"cmd": "cloth_reset", "material": name}));
                let plan = call(json!({"cmd": "cloth_plan", "kind": kind, "q": HOME}));
                play_cloth(&plan);
                let s = call(json!({"cmd": "cloth_state"}));
                for _ in 0..600 {
                    CLOTH.with(|c| c.borrow_mut().cloth.step(CLOTH_DT, DVec3::Z));
                }
                let speed = CLOTH.with(|c| c.borrow().cloth.mean_speed());
                let l = call(json!({"cmd": "cloth_state"}));
                eprintln!(
                    "STRETCH {name:7} {kind:9} speed after 10 s {speed:.4}; {:.3} -> {:.3}  cover {:.2} -> {:.2}",
                    s["max_stretch"].as_f64().unwrap(),
                    l["max_stretch"].as_f64().unwrap(),
                    s["coverage"].as_f64().unwrap(),
                    l["coverage"].as_f64().unwrap()
                );
            }
        }
    }
}
