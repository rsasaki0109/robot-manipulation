//! Path-velocity decomposition: retime a geometric path around the forecast.

use robot_foresight::ForesightError;
use serde::{Deserialize, Serialize};

use crate::{JointTrajectory, JointWaypoint, MotionProblem};

/// Settings of [`time_scale_path`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TimeScaling {
    /// Time step (s) of the search and of the output waypoints.
    pub dt_s: f64,
    /// Path samples the arm may advance per step at full speed.
    pub substeps: usize,
    /// Minimum static clearance (m) along the path.
    pub static_margin_m: f64,
}

impl Default for TimeScaling {
    fn default() -> Self {
        Self {
            dt_s: 0.1,
            substeps: 4,
            static_margin_m: 0.0,
        }
    }
}

const UNKNOWN: u8 = 0;
const SAFE: u8 = 1;
/// Largest step of the continuous path check (it is exact at any step).
const SEGMENT_CHECK_STEP_RAD: f64 = 0.5;
const UNSAFE: u8 = 2;

/// Samples `path` so that consecutive samples are at most `step_s` apart
/// at the velocity limits, keeping every vertex of the path so that the
/// polyline through the samples is the path itself.
fn resample(problem: &MotionProblem, path: &[Vec<f64>], step_s: f64) -> Vec<Vec<f64>> {
    let mut out = vec![path[0].clone()];
    for w in path.windows(2) {
        let t = problem.min_time_s(&w[0], &w[1]);
        if t <= 0.0 {
            continue;
        }
        let n = (t / step_s).ceil().max(1.0) as usize;
        for k in 1..=n {
            let u = k as f64 / n as f64;
            out.push(
                w[0].iter()
                    .zip(&w[1])
                    .map(|(x, y)| x + (y - x) * u)
                    .collect(),
            );
        }
    }
    if out.len() == 1 {
        out.push(path[0].clone());
    }
    out
}

/// Retimes a geometric joint path against the problem's forecast.
///
/// The path is resampled so that one sample takes `dt_s / substeps` at the
/// velocity limits; then a breadth-first search over time layers of `dt_s`
/// tracks every reachable path sample, letting the arm advance by up to
/// `substeps` samples, wait, or anything between. A sample is admissible at
/// a step when every link sphere's collision probability is at most the
/// problem threshold at the start, middle and end of that step (every
/// sample swept in the step is checked). The result is the earliest arrival; with nothing moving
/// it is the path at full speed.
///
/// # Errors
///
/// Returns [`ForesightError::NoSolution`] when the path collides with the
/// static scene anywhere along it, the start is already at risk, or the goal cannot be
/// reached within `max_duration_s`.
pub fn time_scale_path(
    problem: &MotionProblem,
    path: &[Vec<f64>],
    scaling: &TimeScaling,
) -> Result<JointTrajectory, ForesightError> {
    retime(problem, path, scaling, true)
}

/// [`time_scale_path`] for a path whose every segment the caller has
/// already found clear of `scaling.static_margin_m` along its whole length
/// ([`MotionProblem::segment_is_clear`] or stricter): the segments are not
/// checked again.
pub(crate) fn time_scale_clear_path(
    problem: &MotionProblem,
    path: &[Vec<f64>],
    scaling: &TimeScaling,
) -> Result<JointTrajectory, ForesightError> {
    retime(problem, path, scaling, false)
}

fn retime(
    problem: &MotionProblem,
    path: &[Vec<f64>],
    scaling: &TimeScaling,
    check_segments: bool,
) -> Result<JointTrajectory, ForesightError> {
    if path.is_empty() || scaling.substeps == 0 || scaling.dt_s.is_nan() || scaling.dt_s <= 0.0 {
        return Err(ForesightError::InvalidInput(
            "empty path or invalid time scaling".into(),
        ));
    }
    for q in path {
        problem.chain.check_q(q)?;
        if !problem.chain.within_limits(q) {
            return Err(ForesightError::NoSolution(
                "path leaves the joint limits".into(),
            ));
        }
    }
    let samples = resample(problem, path, scaling.dt_s / scaling.substeps as f64);
    // The samples are fixed: place their collision spheres once.
    let spheres: Vec<Vec<crate::Sphere>> = samples
        .iter()
        .map(|q| problem.chain.collision_spheres(q))
        .collect();
    // The trajectory follows the path exactly, so the path must be clear
    // along its whole length, not only at the samples.
    if let Some(k) = path.windows(2).position(|w| {
        check_segments
            && !problem.segment_is_clear(
                &w[0],
                &w[1],
                scaling.static_margin_m,
                SEGMENT_CHECK_STEP_RAD,
            )
    }) {
        return Err(ForesightError::NoSolution(format!(
            "path collides with the scene on segment {k}"
        )));
    }
    if path.len() == 1 && problem.static_clearance(&path[0]) <= scaling.static_margin_m {
        return Err(ForesightError::NoSolution(
            "path collides with the scene at its only point".into(),
        ));
    }
    let n = samples.len() - 1;
    let t0 = problem.start_t_s;
    let safe = |s: usize, t: f64| problem.risk_of(&spheres[s], t) <= problem.risk_threshold;
    if !safe(0, t0) {
        return Err(ForesightError::NoSolution(
            "start configuration is at predicted risk".into(),
        ));
    }
    let layers = (problem.max_duration_s / scaling.dt_s).ceil() as usize;
    // parents[k][s] = path sample at layer k - 1 that led to s, or usize::MAX.
    let mut parents: Vec<Vec<usize>> = vec![vec![usize::MAX; n + 1]];
    parents[0][0] = 0;
    // Whether each sample was safe at the end of the previous step, which is
    // the start of this one (UNKNOWN where it was not evaluated).
    let mut end_prev = vec![UNKNOWN; n + 1];
    let mut end_now = vec![UNKNOWN; n + 1];
    let (mut lo, mut hi) = (0usize, 0usize);
    for k in 1..=layers {
        let t_start = t0 + (k - 1) as f64 * scaling.dt_s;
        let t = t0 + k as f64 * scaling.dt_s;
        let prev = &parents[k - 1];
        let top = (hi + scaling.substeps).min(n);
        end_now.fill(UNKNOWN);
        // A sample swept during the step is admissible only if it is safe at
        // the start, middle and end of the step, so the piecewise-linear
        // trajectory stays safe in between.
        let valid: Vec<bool> = (lo..=top)
            .map(|s| {
                let start_ok = match end_prev[s] {
                    SAFE => true,
                    UNSAFE => false,
                    _ => safe(s, t_start),
                };
                if !start_ok || !safe(s, t - 0.5 * scaling.dt_s) {
                    return false;
                }
                let end_ok = safe(s, t);
                end_now[s] = if end_ok { SAFE } else { UNSAFE };
                end_ok
            })
            .collect();
        std::mem::swap(&mut end_prev, &mut end_now);
        let mut row = vec![usize::MAX; n + 1];
        let (mut new_lo, mut new_hi) = (usize::MAX, 0usize);
        #[allow(clippy::needless_range_loop)] // `s` indexes `row`, `valid` and `prev`.
        for s in lo..=top {
            // Walk back over consecutive admissible samples to a reachable one.
            let mut b = s;
            loop {
                if !valid[b - lo] {
                    break;
                }
                if prev[b] != usize::MAX {
                    row[s] = b;
                    break;
                }
                if b == lo || s - b >= scaling.substeps {
                    break;
                }
                b -= 1;
            }
            if row[s] != usize::MAX {
                new_lo = new_lo.min(s);
                new_hi = new_hi.max(s);
            }
        }
        parents.push(row);
        if new_lo == usize::MAX {
            return Err(ForesightError::NoSolution(format!(
                "every path sample is at predicted risk at t = {t:.2} s"
            )));
        }
        if parents[k][n] != usize::MAX {
            return Ok(backtrack(&parents, &samples, t0, scaling.dt_s));
        }
        (lo, hi) = (new_lo, new_hi);
    }
    Err(ForesightError::NoSolution(
        "goal not reached within max_duration_s".into(),
    ))
}

/// The trajectory through the samples each layer reached, including every
/// sample swept in between (spread evenly over the step), so that it
/// follows the path instead of cutting its corners.
fn backtrack(parents: &[Vec<usize>], samples: &[Vec<f64>], t0: f64, dt: f64) -> JointTrajectory {
    let mut reached = Vec::with_capacity(parents.len());
    let mut s = samples.len() - 1;
    for k in (0..parents.len()).rev() {
        reached.push(s);
        s = parents[k][s];
    }
    reached.reverse();
    let mut waypoints = vec![JointWaypoint {
        t_s: t0,
        q: samples[reached[0]].clone(),
    }];
    for (k, w) in reached.windows(2).enumerate() {
        let t_start = t0 + k as f64 * dt;
        let (from, to) = (w[0], w[1]);
        if to == from {
            waypoints.push(JointWaypoint {
                t_s: t_start + dt,
                q: samples[to].clone(),
            });
            continue;
        }
        for (j, q) in samples.iter().enumerate().take(to + 1).skip(from + 1) {
            waypoints.push(JointWaypoint {
                t_s: if j == to {
                    t_start + dt
                } else {
                    t_start + dt * (j - from) as f64 / (to - from) as f64
                },
                q: q.clone(),
            });
        }
    }
    JointTrajectory { waypoints }
}

/// Joint rate limits for [`retime_samples`], one entry per joint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JointRateLimits {
    /// Fastest each joint may turn, rad/s.
    pub velocity: Vec<f64>,
    /// Fastest each joint may speed up or slow down, rad/s².
    pub acceleration: Vec<f64>,
}

impl JointRateLimits {
    /// The Franka Panda's, from its datasheet (jerk not included).
    #[must_use]
    pub fn panda() -> Self {
        Self {
            velocity: vec![2.175, 2.175, 2.175, 2.175, 2.61, 2.61, 2.61],
            acceleration: vec![15.0, 7.5, 10.0, 12.5, 15.0, 20.0, 20.0],
        }
    }
}

/// Times (s, the first 0) at which to pass each sample of `paths`, the
/// joint paths of arms sharing one clock (all the same length), so that
/// sampled every `dt_s` ([`sample_at`]) every joint stays within its
/// `limits`, starting and ending at rest.
///
/// The paths are never passed faster than one sample every `dt_s`, the
/// rate they were made at, nor segment `k` (samples `k` to `k + 1`) in
/// less than `at_least_s[k]` where given; where that is too fast,
/// consecutive samples are spread apart. The joints move straight between samples; at each
/// sample the velocity changes by at most `acceleration · dt_s`, so the
/// samples taken every `dt_s` change velocity at most that much from one
/// step to the next. Rates are only ever lowered, in forward and backward
/// sweeps until every limit holds (time-optimal parameterization over
/// the samples, as TOPP integrates forward and backward along a path).
///
/// # Panics
///
/// Panics if `paths` and `limits` differ in number or a path's samples do
/// not match its limits.
#[must_use]
pub fn retime_samples(
    paths: &[&[Vec<f64>]],
    limits: &[&JointRateLimits],
    dt_s: f64,
    at_least_s: &[f64],
) -> Vec<f64> {
    assert_eq!(paths.len(), limits.len(), "a limit per path");
    let n = paths.iter().map(|p| p.len()).min().unwrap_or(0);
    if n < 2 {
        return vec![0.0; n];
    }
    // every arm's joints side by side
    let vmax: Vec<f64> = limits
        .iter()
        .flat_map(|l| l.velocity.iter().copied())
        .collect();
    let amax: Vec<f64> = limits
        .iter()
        .flat_map(|l| l.acceleration.iter().map(|a| a * dt_s))
        .collect();
    let d: Vec<Vec<f64>> = (0..n - 1)
        .map(|k| {
            let v: Vec<f64> = paths
                .iter()
                .flat_map(|p| p[k + 1].iter().zip(&p[k]).map(|(b, a)| b - a))
                .collect();
            assert_eq!(v.len(), vmax.len(), "samples match their limits");
            v
        })
        .collect();
    // rates: samples a second along each segment
    let mut r: Vec<f64> = d
        .iter()
        .enumerate()
        .map(|(k, dk)| {
            let slowest = at_least_s.get(k).map_or(dt_s, |&t| t.max(dt_s));
            dk.iter()
                .zip(&vmax)
                .filter(|(x, _)| x.abs() > 0.0)
                .map(|(x, v)| v / x.abs())
                .fold(1.0 / slowest, f64::min)
        })
        .collect();
    let rest = |dk: &[f64], rk: &mut f64| {
        let c = dk
            .iter()
            .zip(&amax)
            .filter(|(x, _)| x.abs() > 0.0)
            .map(|(x, a)| a / (x.abs() * *rk))
            .fold(1.0, f64::min);
        *rk *= c;
    };
    rest(&d[0], &mut r[0]);
    rest(&d[n - 2], &mut r[n - 2]);
    // the corner between segments k - 1 and k: lower the faster segment
    // (the slower kept) if that can satisfy it, else both together
    let corner = |r: &mut [f64], k: usize| -> bool {
        let (hi, lo) = if r[k] >= r[k - 1] {
            (k, k - 1)
        } else {
            (k - 1, k)
        };
        let violated = d[hi]
            .iter()
            .zip(&d[lo])
            .zip(&amax)
            .any(|((x, w), a)| (x * r[hi] - w * r[lo]).abs() > a * (1.0 + 1e-9));
        if !violated {
            return false;
        }
        let (mut low, mut high) = (0.0_f64, r[hi]);
        for ((x, w), a) in d[hi].iter().zip(&d[lo]).zip(&amax) {
            let w = w * r[lo];
            if x.abs() > 0.0 {
                let (p, q) = ((w - a) / x, (w + a) / x);
                low = low.max(p.min(q));
                high = high.min(p.max(q));
            } else if w.abs() > *a {
                high = -1.0;
            }
        }
        if low <= high && high > 0.0 {
            r[hi] = high;
        } else {
            let c = d[hi]
                .iter()
                .zip(&d[lo])
                .zip(&amax)
                .map(|((x, w), a)| a / (x * r[hi] - w * r[lo]).abs().max(1e-300))
                .fold(1.0, f64::min);
            r[hi] *= c;
            r[lo] *= c;
        }
        true
    };
    for _ in 0..10_000 {
        let mut changed = false;
        for k in 1..n - 1 {
            changed |= corner(&mut r, k);
        }
        for k in (1..n - 1).rev() {
            changed |= corner(&mut r, k);
        }
        if !changed {
            break;
        }
    }
    let mut t = Vec::with_capacity(n);
    t.push(0.0);
    for rk in &r {
        t.push(t.last().unwrap() + 1.0 / rk);
    }
    t
}

/// The joints along `path`, passed at `times` (see [`retime_samples`]),
/// at time `t_s`: straight between samples, held before and after.
#[must_use]
pub fn joints_at(path: &[Vec<f64>], times: &[f64], t_s: f64) -> Vec<f64> {
    let k = times.partition_point(|&x| x <= t_s);
    if k == 0 {
        return path[0].clone();
    }
    if k >= path.len() {
        return path[path.len() - 1].clone();
    }
    let s = (t_s - times[k - 1]) / (times[k] - times[k - 1]);
    path[k - 1]
        .iter()
        .zip(&path[k])
        .map(|(a, b)| a + (b - a) * s)
        .collect()
}

/// `path` passed at `times`, sampled every `dt_s` from `dt_s` on, the last
/// sample at the end.
#[must_use]
pub fn sample_at(path: &[Vec<f64>], times: &[f64], dt_s: f64) -> Vec<Vec<f64>> {
    let end = times.last().copied().unwrap_or(0.0);
    let m = (end / dt_s - 1e-9).ceil().max(1.0) as usize;
    (1..=m)
        .map(|j| joints_at(path, times, (j as f64 * dt_s).min(end)))
        .collect()
}

/// The largest fraction of a joint speed or acceleration limit used by
/// joints sampled every `dt_s` (the samples after the start `from`),
/// starting and ending at rest.
#[must_use]
pub fn limit_use(from: &[f64], samples: &[Vec<f64>], limits: &JointRateLimits, dt_s: f64) -> f64 {
    let mut v: Vec<Vec<f64>> = vec![vec![0.0; from.len()]];
    let mut prev = from;
    for q in samples {
        v.push(q.iter().zip(prev).map(|(b, a)| (b - a) / dt_s).collect());
        prev = q;
    }
    v.push(vec![0.0; from.len()]);
    let speed = v
        .iter()
        .flat_map(|x| x.iter().zip(&limits.velocity).map(|(a, b)| a.abs() / b))
        .fold(0.0, f64::max);
    let acc = v
        .windows(2)
        .flat_map(|w| {
            w[1].iter()
                .zip(&w[0])
                .zip(&limits.acceleration)
                .map(|((b, a), l)| (b - a).abs() / dt_s / l)
        })
        .fold(0.0, f64::max);
    speed.max(acc)
}

#[cfg(test)]
mod rate_tests {
    use super::*;

    #[test]
    fn retimed_samples_keep_within_the_limits() {
        let l = JointRateLimits::panda();
        let dt = 1.0 / 30.0;
        // a jerky path: random steps of up to 0.3 rad a sample, with stops
        let mut s = 7_u64;
        let mut rnd = || {
            s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
            (s >> 11) as f64 / (1u64 << 53) as f64 - 0.5
        };
        let mut q = vec![0.0; 7];
        let mut path = vec![q.clone()];
        for k in 0..300 {
            if k % 50 > 5 {
                q = q.iter().map(|x| x + 0.6 * rnd()).collect();
            }
            path.push(q.clone());
        }
        let other: Vec<Vec<f64>> = path
            .iter()
            .map(|q| q.iter().map(|x| -0.5 * x).collect())
            .collect();
        let t = retime_samples(&[&path, &other], &[&l, &l], dt, &[]);
        assert_eq!(t.len(), path.len());
        assert!(t.windows(2).all(|w| w[1] - w[0] >= dt * (1.0 - 1e-9)));
        for p in [&path, &other] {
            let qs = sample_at(p, &t, dt);
            assert_eq!(qs.last(), p.last());
            let u = limit_use(&p[0], &qs, &l, dt);
            assert!(u <= 1.0 + 1e-6, "{u} of a limit");
        }
        // a slow path is left at its pace
        let slow: Vec<Vec<f64>> = (0..60)
            .map(|k| vec![0.001 * f64::from(k).sin(); 7])
            .collect();
        let t = retime_samples(&[&slow], &[&l], dt, &[]);
        assert!((t[59] - 59.0 * dt).abs() < 1e-9);
        // and kept at least as slow as asked
        let t = retime_samples(&[&slow], &[&l], dt, &[0.1; 59]);
        assert!((t[59] - 5.9).abs() < 1e-9);
    }
}
