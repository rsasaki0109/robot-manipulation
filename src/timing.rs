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
        !problem.segment_is_clear(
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
