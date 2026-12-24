//! Parameter tuning suites: named, bounded parameters and deterministic
//! benchmarks that score them, for a tuner (a person, a search, or an AI
//! agent over MCP, see `robot-manipulation-mcp`) to improve.
//!
//! The suites never give the tuner a way around the safety checks: the
//! certifier stays in the loop, and the planning suite re-checks every
//! returned path more densely than the planner did and reports collisions as
//! a metric. Each suite has a `train` split for tuning and a `test` split,
//! with different queries or seeds, to tell overfitting from improvement.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Instant;

use glam::DVec3;
use robot_foresight::{ForecastSet, HybridPipeline, SplitMix64};
use serde::{Deserialize, Serialize};

use crate::{
    run_episode, Aabb, Architecture, DetourProposer, DirectJointProposer, Episode,
    JointPathLengthCritic, JointTrajectory, ManipScene, MotionCertifier, MotionDurationCritic,
    MotionProblem, MotionRiskCritic, ReactiveConfig, RrtConnectProposer, SerialChain, TimeScaling,
};

const PANDA_URDF: &str = include_str!("../assets/panda_arm.urdf");
const PANDA_SRDF: &str = include_str!("../assets/panda.srdf");
const PANDA_HULLS: &str = include_str!("../assets/panda_hulls.txt");

/// The Franka Panda of `assets/`: capsules containing MoveIt's collision
/// meshes and MoveIt's self-collision exceptions.
///
/// # Panics
///
/// Never for the bundled assets.
#[must_use]
pub fn panda() -> SerialChain {
    SerialChain::from_urdf_with_hulls(PANDA_URDF, "panda_link0", "panda_hand_tcp", PANDA_HULLS)
        .and_then(|arm| arm.with_srdf_self_collision(PANDA_SRDF))
        .expect("bundled Panda URDF and SRDF")
}

fn aabb(min: [f64; 3], max: [f64; 3]) -> Aabb {
    Aabb {
        min_m: DVec3::from_array(min),
        max_m: DVec3::from_array(max),
    }
}

/// Benchmark scenes in the Panda's base frame: none, a table with a post in
/// front of the arm, and a three-shelf bookcase on the table.
#[must_use]
pub fn panda_scenes() -> Vec<(&'static str, Vec<Aabb>)> {
    let table = aabb([0.3, -0.8, -0.05], [1.1, 0.8, 0.0]);
    let mut shelf = vec![
        aabb([0.55, -0.5, 0.0], [0.85, 0.5, 0.02]),
        aabb([0.55, -0.5, 0.36], [0.85, 0.5, 0.38]),
        aabb([0.55, -0.5, 0.72], [0.85, 0.5, 0.74]),
        aabb([0.83, -0.5, 0.0], [0.85, 0.5, 0.74]),
        aabb([0.55, -0.52, 0.0], [0.85, -0.5, 0.74]),
        aabb([0.55, 0.5, 0.0], [0.85, 0.52, 0.74]),
    ];
    shelf.push(table);
    vec![
        ("free", vec![]),
        (
            "table_post",
            vec![table, aabb([0.40, -0.06, 0.0], [0.52, 0.06, 0.9])],
        ),
        ("shelf", shelf),
    ]
}

/// A static motion problem for `arm` among `boxes`.
#[must_use]
pub fn static_problem(
    arm: &Arc<SerialChain>,
    boxes: &[Aabb],
    start_q: Vec<f64>,
    goal_q: Vec<f64>,
) -> MotionProblem {
    MotionProblem {
        chain: arm.clone(),
        scene: Arc::new(ManipScene {
            spheres: vec![],
            boxes: boxes.to_vec(),
        }),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_q,
        goal_q,
        start_t_s: 0.0,
        risk_threshold: 0.01,
        max_duration_s: 60.0,
    }
}

/// `n` random start/goal pairs, free in `arm`'s model among `boxes`.
#[must_use]
pub fn random_queries(
    arm: &Arc<SerialChain>,
    boxes: &[Aabb],
    n: usize,
    rng: &mut SplitMix64,
) -> Vec<(Vec<f64>, Vec<f64>)> {
    let mut sample = || loop {
        let q: Vec<f64> = arm
            .joints
            .iter()
            .map(|j| rng.uniform(j.lower, j.upper))
            .collect();
        if static_problem(arm, boxes, q.clone(), q.clone()).static_clearance(&q) > 0.0 {
            return q;
        }
    };
    (0..n).map(|_| (sample(), sample())).collect()
}

/// A tunable parameter.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ParamSpec {
    /// Name, `group.name`.
    pub name: String,
    /// What it does and what trading it changes.
    pub description: String,
    /// Smallest allowed value.
    pub min: f64,
    /// Largest allowed value.
    pub max: f64,
    /// Whether it is rounded to an integer.
    pub integer: bool,
    /// The crate's default.
    pub default: f64,
}

fn spec(
    name: &str,
    description: &str,
    min: f64,
    max: f64,
    integer: bool,
    default: f64,
) -> ParamSpec {
    ParamSpec {
        name: name.into(),
        description: description.into(),
        min,
        max,
        integer,
        default,
    }
}

/// Which half of a suite's queries or seeds to score.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Split {
    /// For tuning.
    Train,
    /// Held out: check that an improvement generalizes.
    Test,
}

/// A benchmark whose parameters can be tuned.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Suite {
    /// Franka Panda motion planning (`default_motion_pipeline` with its
    /// parameters exposed) in three static scenes.
    PandaPlanning,
    /// Picking a box off a conveyor whose speed wobbles, with the streaming
    /// perceive-plan-servo architecture of [`run_episode`].
    Conveyor,
}

/// Scores of one evaluation, by name.
pub type Metrics = BTreeMap<String, f64>;

impl Suite {
    /// Every suite.
    pub const ALL: [Suite; 2] = [Suite::PandaPlanning, Suite::Conveyor];

    /// Its name, as in the MCP tools.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Suite::PandaPlanning => "panda_planning",
            Suite::Conveyor => "conveyor",
        }
    }

    /// The suite called `name`.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Suite> {
        Suite::ALL.into_iter().find(|s| s.name() == name)
    }

    /// What it measures and which way the metrics should go.
    #[must_use]
    pub fn description(self) -> &'static str {
        match self {
            Suite::PandaPlanning => {
                "Franka Panda planning: straight joint path, then RRT-Connect with \
                 shortcutting, retimed at the velocity limits and certified. Queries are \
                 random start/goal pairs in three scenes (free, table_post, shelf). Metrics: \
                 solved_rate (higher is better), median_ms / p95_ms planning time and \
                 median_path_rad / median_duration_s (lower is better), and colliding_paths, \
                 paths that collide when re-checked every 0.005 rad and every 2 ms (must stay \
                 0: a faster setting that lets collisions through is not an improvement)."
            }
            Suite::Conveyor => {
                "A 5 cm box on a belt at 15 cm/s whose speed wobbles by 15 %; a 6-axis arm \
                 tracks it with a 30 Hz camera (60 ms latency), a Kalman filter, a \
                 task-space MPC and a 500 Hz servo, then descends and grasps. Metrics: \
                 success_rate (higher is better), median_grasp_s and mean_failed_grasps \
                 (lower is better), and median_rms_accel_radps2 and \
                 median_peak_accel_radps2, the joint accelerations up to the grasp (how \
                 hard the arm is driven: report them with any speed-up). Tool speed and \
                 acceleration are hardware limits and are not tunable."
            }
        }
    }

    /// Its parameters with their bounds and defaults.
    #[must_use]
    pub fn parameters(self) -> Vec<ParamSpec> {
        match self {
            Suite::PandaPlanning => {
                let rrt = RrtConnectProposer::default();
                let ts = TimeScaling::default();
                let cert = MotionCertifier::default();
                vec![
                    spec("rrt.step_rad", "RRT-Connect extension step (rad).", 0.05, 1.5, false, rrt.step_rad),
                    spec("rrt.max_iterations", "RRT-Connect sample budget before giving up.", 100.0, 50_000.0, true, rrt.max_iterations as f64),
                    spec("rrt.shortcut_iterations", "Random shortcut attempts on the found path: shorter paths, more time.", 0.0, 2000.0, true, rrt.shortcut_iterations as f64),
                    spec("rrt.check_resolution_rad", "Largest step (rad) of the continuous edge collision check. Edges are checked along their whole length at any value; smaller steps only add checks.", 0.005, 1.5, false, rrt.check_resolution_rad),
                    spec("scaling.dt_s", "Time step (s) of the retiming search and of the output waypoints.", 0.02, 0.5, false, ts.dt_s),
                    spec("scaling.substeps", "Path samples per retiming step at full speed.", 1.0, 16.0, true, ts.substeps as f64),
                    spec("scaling.static_margin_m", "Clearance (m) every planned sample must keep from obstacles and the arm itself.", 0.0, 0.05, false, ts.static_margin_m),
                    spec("certifier.sample_dt_s", "Sampling interval (s) of the final certificate along the trajectory.", 0.002, 0.2, false, cert.sample_dt_s),
                ]
            }
            Suite::Conveyor => {
                let chain = SerialChain::six_dof_arm(DVec3::ZERO);
                let c = ReactiveConfig::conveyor_demo(&chain, 0.15, 0);
                vec![
                    spec("filter.accel_sigma_mps2", "Kalman filter process noise along the belt (m/s^2): how fast it believes the belt speed can change.", 0.005, 2.0, false, c.accel_sigma_mps2),
                    spec("mpc.hz", "Re-planning rate (Hz), also the MPC step.", 5.0, 200.0, false, c.mpc_hz),
                    spec("mpc.steps", "MPC horizon (steps).", 3.0, 60.0, true, c.mpc_steps as f64),
                    spec("mpc.velocity_weight", "MPC weight of matching the object's velocity, against its position.", 0.0, 1.0, false, c.mpc_velocity_weight),
                    spec("mpc.effort_weight", "MPC weight of acceleration effort, against position.", 0.0, 0.1, false, c.mpc_effort_weight),
                    spec("servo.control_hz", "Joint servo rate (Hz).", 50.0, 1000.0, false, c.control_hz),
                    spec("grasp.hover_m", "Height (m) above the grasp at which the arm tracks before descending.", 0.02, 0.3, false, c.hover_m),
                    spec("grasp.descend_mps", "Descent speed (m/s).", 0.05, 0.6, false, c.descend_mps),
                    spec("grasp.descend_sigma_m", "Largest position uncertainty (m) of the estimate at which the arm starts descending.", 0.001, 0.05, false, 0.004),
                ]
            }
        }
    }

    /// The defaults, by name.
    #[must_use]
    pub fn defaults(self) -> BTreeMap<String, f64> {
        self.parameters()
            .into_iter()
            .map(|p| (p.name, p.default))
            .collect()
    }

    /// Checks `values` against the bounds and rounds integers.
    ///
    /// # Errors
    ///
    /// The first unknown name or out-of-range value.
    pub fn validate(self, values: &BTreeMap<String, f64>) -> Result<BTreeMap<String, f64>, String> {
        let specs = self.parameters();
        let mut out = BTreeMap::new();
        for (name, v) in values {
            let Some(s) = specs.iter().find(|s| &s.name == name) else {
                return Err(format!(
                    "unknown parameter `{name}` for suite {}",
                    self.name()
                ));
            };
            if !v.is_finite() || *v < s.min || *v > s.max {
                return Err(format!("{name} = {v} is outside [{}, {}]", s.min, s.max));
            }
            out.insert(name.clone(), if s.integer { v.round() } else { *v });
        }
        Ok(out)
    }

    /// Scores `params` (the defaults where missing) on `split`, with `size`
    /// queries per scene or episodes. Deterministic except for the timings.
    ///
    /// # Errors
    ///
    /// Invalid parameters (see [`Suite::validate`]).
    pub fn evaluate(
        self,
        params: &BTreeMap<String, f64>,
        split: Split,
        size: usize,
    ) -> Result<Metrics, String> {
        let mut p = self.defaults();
        p.extend(self.validate(params)?);
        Ok(match self {
            Suite::PandaPlanning => panda_planning(&p, split, size),
            Suite::Conveyor => conveyor(&p, split, size),
        })
    }
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

fn percentile(mut v: Vec<f64>, p: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    v[((p * v.len() as f64).ceil() as usize).clamp(1, v.len()) - 1]
}

/// Whether `traj` collides when checked every `step_rad` of joint motion
/// and every `step_s`.
fn densely_collides(p: &MotionProblem, traj: &JointTrajectory, step_rad: f64, step_s: f64) -> bool {
    traj.waypoints.windows(2).any(|w| {
        let dq = w[0]
            .q
            .iter()
            .zip(&w[1].q)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0, f64::max);
        let n = ((dq / step_rad).max((w[1].t_s - w[0].t_s) / step_s))
            .ceil()
            .max(1.0) as usize;
        (0..=n).any(|k| {
            let u = k as f64 / n as f64;
            let q: Vec<f64> = w[0]
                .q
                .iter()
                .zip(&w[1].q)
                .map(|(a, b)| a + (b - a) * u)
                .collect();
            p.static_clearance(&q) <= 0.0
        })
    })
}

/// The motion pipeline of [`Suite::PandaPlanning`] with parameters `p`
/// (validated, see [`Suite::validate`]).
#[must_use]
pub fn panda_pipeline(
    p: &BTreeMap<String, f64>,
    seed: u64,
) -> HybridPipeline<MotionProblem, JointTrajectory> {
    let scaling = TimeScaling {
        dt_s: p["scaling.dt_s"],
        substeps: p["scaling.substeps"] as usize,
        static_margin_m: p["scaling.static_margin_m"],
    };
    let rrt = RrtConnectProposer {
        step_rad: p["rrt.step_rad"],
        max_iterations: p["rrt.max_iterations"] as usize,
        shortcut_iterations: p["rrt.shortcut_iterations"] as usize,
        check_resolution_rad: p["rrt.check_resolution_rad"],
        scaling,
    };
    let certifier = MotionCertifier {
        sample_dt_s: p["certifier.sample_dt_s"],
        ..MotionCertifier::default()
    };
    HybridPipeline::new(seed)
        .with_proposer(DirectJointProposer { scaling })
        .with_proposer(DetourProposer { rrt })
        .with_critic(1.0, MotionDurationCritic)
        .with_critic(0.1, JointPathLengthCritic)
        .with_critic(5.0, MotionRiskCritic::default())
        .with_certifier(certifier)
}

fn panda_planning(p: &BTreeMap<String, f64>, split: Split, size: usize) -> Metrics {
    let arm = Arc::new(panda());
    let mut rng = SplitMix64::new(match split {
        Split::Train => 101,
        Split::Test => 202,
    });
    let (mut times, mut lengths, mut durations) = (Vec::new(), Vec::new(), Vec::new());
    let (mut total, mut solved, mut colliding) = (0usize, 0usize, 0usize);
    for (name, boxes) in panda_scenes() {
        for (i, (start, goal)) in random_queries(&arm, &boxes, size, &mut rng)
            .into_iter()
            .enumerate()
        {
            total += 1;
            let problem = static_problem(&arm, &boxes, start, goal);
            let pipeline = panda_pipeline(p, i as u64 + 31 * name.len() as u64);
            let t = Instant::now();
            let d = pipeline.decide(&problem);
            times.push(t.elapsed().as_secs_f64() * 1e3);
            if let Some(sel) = d.selected() {
                let traj = &sel.candidate.solution;
                solved += 1;
                lengths.push(traj.path_length_rad());
                durations.push(traj.duration_s());
                if densely_collides(&problem, traj, 0.005, 0.002) {
                    colliding += 1;
                }
            }
        }
    }
    Metrics::from([
        ("queries".into(), total as f64),
        ("solved_rate".into(), solved as f64 / total.max(1) as f64),
        ("median_ms".into(), median(times.clone())),
        ("p95_ms".into(), percentile(times, 0.95)),
        ("median_path_rad".into(), median(lengths)),
        ("median_duration_s".into(), median(durations)),
        ("colliding_paths".into(), colliding as f64),
    ])
}

fn conveyor(p: &BTreeMap<String, f64>, split: Split, size: usize) -> Metrics {
    let chain = SerialChain::six_dof_arm(DVec3::ZERO);
    let arch = Architecture::Streaming {
        descend_sigma_m: p["grasp.descend_sigma_m"],
    };
    let offset = match split {
        Split::Train => 1000,
        Split::Test => 2000,
    };
    let (mut grasped, mut times, mut failed) = (0usize, Vec::new(), 0usize);
    let (mut rms_accel, mut peak_accel) = (Vec::new(), Vec::new());
    for k in 0..size as u64 {
        let seed = offset + k;
        let mut cfg = ReactiveConfig::conveyor_demo(&chain, 0.15, seed);
        cfg.accel_sigma_mps2 = p["filter.accel_sigma_mps2"];
        cfg.mpc_hz = p["mpc.hz"];
        cfg.mpc_steps = p["mpc.steps"] as usize;
        cfg.mpc_velocity_weight = p["mpc.velocity_weight"];
        cfg.mpc_effort_weight = p["mpc.effort_weight"];
        cfg.control_hz = p["servo.control_hz"];
        cfg.hover_m = p["grasp.hover_m"];
        cfg.descend_mps = p["grasp.descend_mps"];
        let e = run_episode(&chain, &cfg, arch, seed);
        failed += e.failures.len();
        let (rms, peak) = joint_acceleration(&e);
        rms_accel.push(rms);
        peak_accel.push(peak);
        if let Some(t) = e.grasped_s {
            grasped += 1;
            times.push(t);
        }
    }
    Metrics::from([
        ("episodes".into(), size as f64),
        ("success_rate".into(), grasped as f64 / size.max(1) as f64),
        ("median_grasp_s".into(), median(times)),
        (
            "mean_failed_grasps".into(),
            failed as f64 / size.max(1) as f64,
        ),
        ("median_rms_accel_radps2".into(), median(rms_accel)),
        ("median_peak_accel_radps2".into(), median(peak_accel)),
    ])
}

/// RMS and peak joint acceleration (rad/s^2) of an episode until the grasp
/// (or its end), from second differences of its recorded samples.
fn joint_acceleration(e: &Episode) -> (f64, f64) {
    let end = e.grasped_s.unwrap_or(f64::INFINITY);
    let (mut sum, mut n, mut peak) = (0.0, 0usize, 0.0f64);
    for w in e.samples.windows(3).filter(|w| w[2].t_s <= end) {
        let (h1, h2) = (w[1].t_s - w[0].t_s, w[2].t_s - w[1].t_s);
        if h1 <= 0.0 || h2 <= 0.0 {
            continue;
        }
        for ((a, b), c) in w[0].q.iter().zip(&w[1].q).zip(&w[2].q) {
            let acc = 2.0 * ((c - b) / h2 - (b - a) / h1) / (h1 + h2);
            sum += acc * acc;
            n += 1;
            peak = peak.max(acc.abs());
        }
    }
    ((sum / n.max(1) as f64).sqrt(), peak)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_are_valid_and_bounds_are_enforced() {
        for suite in Suite::ALL {
            let d = suite.defaults();
            assert_eq!(suite.validate(&d).unwrap(), d, "{}", suite.name());
            assert_eq!(Suite::from_name(suite.name()), Some(suite));
        }
        let bad = BTreeMap::from([("rrt.step_rad".to_string(), 9.0)]);
        assert!(Suite::PandaPlanning.validate(&bad).is_err());
        let unknown = BTreeMap::from([("nope".to_string(), 1.0)]);
        assert!(Suite::Conveyor.validate(&unknown).is_err());
        let rounded = BTreeMap::from([("mpc.steps".to_string(), 7.6)]);
        assert_eq!(
            Suite::Conveyor.validate(&rounded).unwrap()["mpc.steps"],
            8.0
        );
    }

    #[test]
    fn evaluations_are_deterministic_and_splits_differ() {
        let none = BTreeMap::new();
        let a = Suite::PandaPlanning
            .evaluate(&none, Split::Train, 3)
            .unwrap();
        let b = Suite::PandaPlanning
            .evaluate(&none, Split::Train, 3)
            .unwrap();
        for k in ["solved_rate", "median_path_rad", "colliding_paths"] {
            assert_eq!(a[k], b[k], "{k}");
        }
        assert_eq!(a["queries"], 9.0);
        assert_eq!(a["colliding_paths"], 0.0);
        let c = Suite::Conveyor.evaluate(&none, Split::Train, 2).unwrap();
        let d = Suite::Conveyor.evaluate(&none, Split::Test, 2).unwrap();
        assert_eq!(c["episodes"], 2.0);
        assert!(c["success_rate"] > 0.0 && d["success_rate"] > 0.0);
    }
}
