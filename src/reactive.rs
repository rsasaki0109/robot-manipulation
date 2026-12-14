//! Moving while perceiving: picking an object off a conveyor with
//! perception, planning and control running asynchronously, against the
//! stop-look-plan-move loop.
//!
//! Three loops share a simulated clock (1 ms ticks, so runs are
//! reproducible; no OS threads):
//!
//! - **perception**: a wrist camera captures frames at [`WristCamera::rate_hz`];
//!   each arrives [`WristCamera::latency_s`] later with noise that shrinks as
//!   the camera gets closer to the object (moving closer is how the arm
//!   reduces its own uncertainty);
//! - **estimation / world model**: [`MotionFilter`], a constant-velocity
//!   Kalman filter that takes the delayed frames at their capture time and
//!   predicts the object forward to any time;
//! - **planning**: [`Architecture::Streaming`] re-solves a task-space MPC
//!   ([`TaskSpaceMpc`]) at [`ReactiveConfig::mpc_hz`] against the predicted
//!   motion and descends once the estimate is sharp enough;
//!   [`Architecture::StopAndGo`] stops, looks, plans one open-loop intercept
//!   and executes it blind;
//! - **control**: a joint servo at [`ReactiveConfig::control_hz`] follows the
//!   current tool reference through warm-started full-pose IK, under joint
//!   speed limits.
//!
//! Grasp contact uses the active-grasping model ([`crate::grasp_outcome`]):
//! a fingertip over the object when it reaches the top face is a collision,
//! and the jaws hold only if they close around it. Both architectures get
//! the same camera, filter, speed limits, gripper and servo; only the
//! architecture differs. Planning compute time is charged to neither.

use glam::{DAffine3, DMat3, DVec3};
use robot_foresight::SplitMix64;
use serde::{Deserialize, Serialize};

use crate::{
    grasp_outcome, BarObject, GraspOutcome, ObjectState, ParallelGripper, SerialChain, TopDownGrasp,
};

/// An object riding a conveyor along +y, its speed wobbling sinusoidally
/// (belt slip, uneven loading) so that a single velocity estimate goes stale.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ConveyorObject {
    /// Shape (the bar's local y is along the belt).
    pub object: BarObject,
    /// Centre (x, y) at `t = 0` (m).
    pub start_xy_m: [f64; 2],
    /// Mean belt speed (m/s).
    pub speed_mps: f64,
    /// Relative speed wobble amplitude.
    pub wobble: f64,
    /// Wobble period (s).
    pub wobble_period_s: f64,
    /// Wobble phase (rad).
    pub wobble_phase_rad: f64,
}

impl ConveyorObject {
    /// Planar state at time `t_s`.
    #[must_use]
    pub fn state_at(&self, t_s: f64) -> ObjectState {
        let w = std::f64::consts::TAU / self.wobble_period_s;
        let ph = self.wobble_phase_rad;
        // integral of v (1 + a sin(w t + ph))
        let y = self.start_xy_m[1]
            + self.speed_mps * (t_s + self.wobble / w * (ph.cos() - (w * t_s + ph).cos()));
        ObjectState {
            x_m: self.start_xy_m[0],
            y_m: y,
            yaw_rad: 0.0,
            com_m: 0.0,
        }
    }

    /// Centre at time `t_s` (m).
    #[must_use]
    pub fn centre_at(&self, t_s: f64) -> DVec3 {
        self.state_at(t_s).centre(self.object.centre_z_m())
    }
}

/// A camera on the wrist, looking down past the fingers.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct WristCamera {
    /// Frame rate (Hz).
    pub rate_hz: f64,
    /// Capture-to-estimate latency (s).
    pub latency_s: f64,
    /// Position noise at zero range (m).
    pub sigma0_m: f64,
    /// Additional position noise per metre of range.
    pub sigma_per_m: f64,
}

impl Default for WristCamera {
    fn default() -> Self {
        Self {
            rate_hz: 30.0,
            latency_s: 0.06,
            sigma0_m: 0.002,
            sigma_per_m: 0.012,
        }
    }
}

impl WristCamera {
    /// Position noise (m) at `range_m`.
    #[must_use]
    pub fn sigma_m(&self, range_m: f64) -> f64 {
        self.sigma0_m + self.sigma_per_m * range_m
    }
}

/// A constant-velocity Kalman filter over an object's (x, y), taking each
/// measurement at its capture time and predicting to any later time.
#[derive(Clone, Debug)]
pub struct MotionFilter {
    /// Process noise per axis (x, y): white acceleration (m/s^2, one sigma).
    pub accel_sigma_mps2: [f64; 2],
    /// Prior speed standard deviation per axis (x, y) at the first frame
    /// (m/s); zero for an axis the object cannot move along.
    pub speed_prior_mps: [f64; 2],
    t_s: f64,
    // per axis: [p, v] and covariance [[pp, pv], [pv, vv]]
    x: [[f64; 2]; 2],
    p: [[f64; 3]; 2],
    initialized: bool,
}

/// A filter prediction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MotionEstimate {
    /// Predicted centre (x, y; z = 0) (m).
    pub position_m: DVec3,
    /// Predicted velocity (m/s).
    pub velocity_mps: DVec3,
    /// RMS position standard deviation over x and y (m).
    pub sigma_m: f64,
}

impl MotionFilter {
    /// An empty filter.
    #[must_use]
    pub fn new(accel_sigma_mps2: [f64; 2], speed_prior_mps: [f64; 2]) -> Self {
        Self {
            accel_sigma_mps2,
            speed_prior_mps,
            t_s: 0.0,
            x: [[0.0; 2]; 2],
            p: [[0.0; 3]; 2],
            initialized: false,
        }
    }

    /// Whether a measurement has arrived.
    #[must_use]
    pub fn is_initialized(&self) -> bool {
        self.initialized
    }

    fn propagate(&self, axis: usize, dt: f64) -> ([f64; 2], [f64; 3]) {
        let [p, v] = self.x[axis];
        let [pp, pv, vv] = self.p[axis];
        let q = self.accel_sigma_mps2[axis].powi(2);
        let x = [p + v * dt, v];
        let pp2 = pp + 2.0 * dt * pv + dt * dt * vv + q * dt.powi(4) / 4.0;
        let pv2 = pv + dt * vv + q * dt.powi(3) / 2.0;
        let vv2 = vv + q * dt * dt;
        (x, [pp2, pv2, vv2])
    }

    /// Fuses a measurement of the centre `z` captured at `t_capture_s`
    /// with noise `sigma_m`. Measurements must arrive in capture order.
    pub fn update(&mut self, t_capture_s: f64, z: DVec3, sigma_m: f64) {
        let r = sigma_m * sigma_m;
        if !self.initialized {
            for (axis, zi) in [z.x, z.y].into_iter().enumerate() {
                self.x[axis] = [zi, 0.0];
                self.p[axis] = [r, 0.0, self.speed_prior_mps[axis].powi(2)];
            }
            self.t_s = t_capture_s;
            self.initialized = true;
            return;
        }
        let dt = (t_capture_s - self.t_s).max(0.0);
        for (axis, zi) in [z.x, z.y].into_iter().enumerate() {
            let (x, [pp, pv, vv]) = self.propagate(axis, dt);
            let s = pp + r;
            let (k0, k1) = (pp / s, pv / s);
            let innov = zi - x[0];
            self.x[axis] = [x[0] + k0 * innov, x[1] + k1 * innov];
            self.p[axis] = [(1.0 - k0) * pp, (1.0 - k0) * pv, vv - k1 * pv];
        }
        self.t_s = t_capture_s;
    }

    /// The estimate at `t_s` (at or after the last capture).
    #[must_use]
    pub fn predict(&self, t_s: f64) -> Option<MotionEstimate> {
        if !self.initialized {
            return None;
        }
        let dt = (t_s - self.t_s).max(0.0);
        let (ax, px) = self.propagate(0, dt);
        let (ay, py) = self.propagate(1, dt);
        Some(MotionEstimate {
            position_m: DVec3::new(ax[0], ay[0], 0.0),
            velocity_mps: DVec3::new(ax[1], ay[1], 0.0),
            sigma_m: (0.5 * (px[0] + py[0])).sqrt(),
        })
    }
}

/// Linear MPC on a double integrator per tool axis: horizon `steps` of
/// `dt_s`, acceleration bounds as hard constraints, solved by accelerated
/// projected gradient warm-started from the previous solution. A reference
/// governor keeps the speed limit: reference step `k` is pulled to within
/// `max_speed_mps * k * dt_s` of the start, and reference velocities are
/// capped at `max_speed_mps`.
#[derive(Clone, Debug)]
pub struct TaskSpaceMpc {
    /// Step (s).
    pub dt_s: f64,
    /// Horizon steps.
    pub steps: usize,
    /// Acceleration bound per axis (m/s^2).
    pub max_accel_mps2: f64,
    /// Speed bound enforced by the reference governor (m/s).
    pub max_speed_mps: f64,
    /// Position tracking weight.
    pub position_weight: f64,
    /// Velocity tracking weight.
    pub velocity_weight: f64,
    /// Effort weight.
    pub effort_weight: f64,
    /// Solver iterations per solve.
    pub iterations: usize,
    warm: [Vec<f64>; 3],
}

/// One MPC step: the tool's predicted position and velocity.
pub type MpcState = (DVec3, DVec3);

impl TaskSpaceMpc {
    /// An MPC with the given step and horizon and default weights.
    #[must_use]
    pub fn new(dt_s: f64, steps: usize, max_accel_mps2: f64, max_speed_mps: f64) -> Self {
        Self {
            dt_s,
            steps,
            max_accel_mps2,
            max_speed_mps,
            position_weight: 1.0,
            velocity_weight: 0.01,
            effort_weight: 1e-4,
            iterations: 60,
            warm: [vec![0.0; steps], vec![0.0; steps], vec![0.0; steps]],
        }
    }

    /// Solves from tool position `p0` and velocity `v0` against references
    /// `refs` (position, velocity) for steps `1..=steps`; returns the
    /// predicted states for steps `0..=steps`.
    pub fn solve(&mut self, p0: DVec3, v0: DVec3, refs: &[MpcState]) -> Vec<MpcState> {
        assert_eq!(refs.len(), self.steps, "one reference per step");
        let vmax = self.max_speed_mps;
        let refs: Vec<MpcState> = refs
            .iter()
            .enumerate()
            .map(|(k, (p, v))| {
                let reach = vmax * (k + 1) as f64 * self.dt_s;
                (
                    p0 + (*p - p0).clamp_length_max(reach),
                    v.clamp_length_max(vmax),
                )
            })
            .collect();
        let mut out = vec![(p0, v0); self.steps + 1];
        for axis in 0..3 {
            let r_p: Vec<f64> = refs.iter().map(|r| r.0[axis]).collect();
            let r_v: Vec<f64> = refs.iter().map(|r| r.1[axis]).collect();
            let u = self.solve_axis(axis, p0[axis], v0[axis], &r_p, &r_v);
            let (mut p, mut v) = (p0[axis], v0[axis]);
            for (k, uk) in u.iter().enumerate() {
                p += v * self.dt_s + 0.5 * uk * self.dt_s * self.dt_s;
                v += uk * self.dt_s;
                out[k + 1].0[axis] = p;
                out[k + 1].1[axis] = v;
            }
        }
        out
    }

    fn rollout(&self, p0: f64, v0: f64, u: &[f64]) -> (Vec<f64>, Vec<f64>) {
        let (mut p, mut v) = (p0, v0);
        let (mut ps, mut vs) = (Vec::with_capacity(u.len()), Vec::with_capacity(u.len()));
        for uk in u {
            p += v * self.dt_s + 0.5 * uk * self.dt_s * self.dt_s;
            v += uk * self.dt_s;
            ps.push(p);
            vs.push(v);
        }
        (ps, vs)
    }

    fn gradient(&self, p0: f64, v0: f64, u: &[f64], r_p: &[f64], r_v: &[f64]) -> Vec<f64> {
        let n = u.len();
        let dt = self.dt_s;
        let (ps, vs) = self.rollout(p0, v0, u);
        // a_k: d cost / d p_{k+1}, b_k: d cost / d v_{k+1}
        let a: Vec<f64> = (0..n)
            .map(|k| 2.0 * self.position_weight * (ps[k] - r_p[k]))
            .collect();
        let b: Vec<f64> = (0..n)
            .map(|k| 2.0 * self.velocity_weight * (vs[k] - r_v[k]))
            .collect();
        // u_j moves p_{k+1} by dt^2 (k - j + 0.5) and v_{k+1} by dt for k >= j
        let mut g = vec![0.0; n];
        let (mut sum_a, mut sum_ak, mut sum_b) = (0.0, 0.0, 0.0);
        for j in (0..n).rev() {
            sum_a += a[j];
            sum_ak += a[j] * j as f64;
            sum_b += b[j];
            g[j] = 2.0 * self.effort_weight * u[j]
                + dt * dt * (sum_ak - (j as f64 - 0.5) * sum_a)
                + dt * sum_b;
        }
        g
    }

    fn lipschitz(&self) -> f64 {
        let (n, dt) = (self.steps, self.dt_s);
        let mut gp = 0.0;
        let mut gv = 0.0;
        for j in 0..n {
            for k in j..n {
                gp += (dt * dt * (k as f64 - j as f64 + 0.5)).powi(2);
                gv += dt * dt;
            }
        }
        2.0 * self.effort_weight + 2.0 * self.position_weight * gp + 2.0 * self.velocity_weight * gv
    }

    fn solve_axis(&mut self, axis: usize, p0: f64, v0: f64, r_p: &[f64], r_v: &[f64]) -> Vec<f64> {
        let n = self.steps;
        let bound = self.max_accel_mps2;
        let step = 1.0 / self.lipschitz();
        // warm start: shift the previous solution by one step
        let mut u: Vec<f64> = (0..n)
            .map(|k| self.warm[axis][(k + 1).min(n - 1)])
            .collect();
        let mut y = u.clone();
        let mut t = 1.0_f64;
        for _ in 0..self.iterations {
            let g = self.gradient(p0, v0, &y, r_p, r_v);
            let next: Vec<f64> = y
                .iter()
                .zip(&g)
                .map(|(yk, gk)| (yk - step * gk).clamp(-bound, bound))
                .collect();
            let t_next = 0.5 * (1.0 + (1.0 + 4.0 * t * t).sqrt());
            let beta = (t - 1.0) / t_next;
            y = next
                .iter()
                .zip(&u)
                .map(|(nk, uk)| nk + beta * (nk - uk))
                .collect();
            u = next;
            t = t_next;
        }
        self.warm[axis].clone_from(&u);
        u
    }
}

/// How perception, planning and control are put together.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Architecture {
    /// Stop, look for `look_s`, plan one open-loop intercept from the
    /// estimate, execute it without looking; on a failed grasp, lift and
    /// start over.
    StopAndGo {
        /// How long the arm looks while stopped (s).
        look_s: f64,
    },
    /// Perceive, re-plan (MPC) and servo continuously; descend once the
    /// estimate is sharper than `descend_sigma_m` and the tool is over the
    /// predicted object.
    Streaming {
        /// Largest estimate sigma (m) at which the tool commits to descend.
        descend_sigma_m: f64,
    },
}

/// Scenario and robot limits shared by both architectures.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ReactiveConfig {
    /// The object and the belt.
    pub conveyor: ConveyorObject,
    /// The camera.
    pub camera: WristCamera,
    /// The gripper.
    pub gripper: ParallelGripper,
    /// Start configuration (rad).
    pub start_q: Vec<f64>,
    /// The motion filter's process noise along the belt (m/s^2): how hard
    /// the belt may change speed. Both architectures' filters know that the
    /// object does not move across the belt.
    pub accel_sigma_mps2: f64,
    /// Servo rate (Hz).
    pub control_hz: f64,
    /// Re-planning rate of the streaming architecture (Hz); also the MPC's
    /// step.
    pub mpc_hz: f64,
    /// MPC horizon (steps).
    pub mpc_steps: usize,
    /// MPC weight of velocity tracking against position tracking.
    pub mpc_velocity_weight: f64,
    /// MPC weight of acceleration effort against position tracking.
    pub mpc_effort_weight: f64,
    /// Joint speed limit (rad/s).
    pub joint_speed_rps: f64,
    /// Tool speed limit (m/s).
    pub tool_speed_mps: f64,
    /// Tool acceleration limit (m/s^2).
    pub tool_accel_mps2: f64,
    /// Hover height above the grasp height (m).
    pub hover_m: f64,
    /// Descent speed (m/s).
    pub descend_mps: f64,
    /// Time to close the jaws (s).
    pub close_s: f64,
    /// Lift after a grasp or a failure (m).
    pub lift_m: f64,
    /// Give up after this long (s).
    pub time_limit_s: f64,
    /// How often the episode is recorded (s).
    pub record_every_s: f64,
}

impl ReactiveConfig {
    /// The demo scene for [`SerialChain::six_dof_arm`]: a 5 cm box riding a
    /// belt at 15 cm/s (speed wobbling by `wobble`, phase from `seed`) past
    /// the arm, which starts 30 cm above the belt.
    ///
    /// # Panics
    ///
    /// If the start pose is out of the arm's reach.
    #[must_use]
    pub fn conveyor_demo(chain: &SerialChain, wobble: f64, seed: u64) -> ReactiveConfig {
        let object = BarObject {
            size_m: DVec3::new(0.05, 0.05, 0.08),
            base_z_m: -0.22,
            mass_kg: 0.4,
        };
        // start over the belt, tool 30 cm above the box's grasp height
        let ready = DAffine3 {
            matrix3: DMat3::from_cols(DVec3::X, DVec3::NEG_Y, DVec3::NEG_Z),
            translation: DVec3::new(0.45, -0.05, object.top_z_m() - 0.03 + 0.30),
        };
        let start_q = ready_q(chain, ready);
        ReactiveConfig {
            conveyor: ConveyorObject {
                object,
                start_xy_m: [0.45, -0.45],
                speed_mps: 0.15,
                wobble,
                wobble_period_s: 2.0,
                wobble_phase_rad: (seed as f64) * 2.399,
            },
            camera: WristCamera::default(),
            gripper: ParallelGripper::default(),
            start_q,
            accel_sigma_mps2: 0.1,
            control_hz: 500.0,
            mpc_hz: 50.0,
            mpc_steps: 15,
            mpc_velocity_weight: 0.01,
            mpc_effort_weight: 1e-4,
            joint_speed_rps: 3.0,
            tool_speed_mps: 0.6,
            tool_accel_mps2: 3.0,
            hover_m: 0.10,
            descend_mps: 0.3,
            close_s: 0.15,
            lift_m: 0.10,
            time_limit_s: 5.0,
            record_every_s: 0.01,
        }
    }
}

/// Full-pose IK from a few seeds; the first accurate solution.
fn ready_q(chain: &SerialChain, pose: DAffine3) -> Vec<f64> {
    let home = [-0.8, -0.4, 0.8, 0.0, 0.0, 0.0];
    (0..8)
        .map(|k| {
            let mut s = home.to_vec();
            s[3] += 0.8 * f64::from(k) - 2.0;
            s[5] += 0.6 * f64::from(k);
            s
        })
        .find_map(|seed| {
            chain
                .solve_pose_ik(pose, &seed, 300)
                .ok()
                .filter(|r| r.position_error_m < 1e-4 && r.orientation_error_rad < 1e-3)
        })
        .expect("ready pose reachable")
        .q
}

/// What an architecture is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Phase {
    /// No estimate yet.
    Waiting,
    /// Stopped and looking.
    Looking,
    /// Moving to the intercept, or tracking above the object.
    Approaching,
    /// Coming down onto the object.
    Descending,
    /// Closing the jaws.
    Closing,
    /// Lifting after a failed grasp.
    Recovering,
    /// Lifting the grasped object.
    Lifting,
    /// Grasped and lifted.
    Done,
    /// Out of time.
    TimedOut,
}

/// One recorded instant.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EpisodeSample {
    /// Time (s).
    pub t_s: f64,
    /// Arm configuration (rad).
    pub q: Vec<f64>,
    /// Jaw opening (m).
    pub opening_m: f64,
    /// True object centre (m).
    pub object_m: DVec3,
    /// The filter's estimate of the centre now (m), if any.
    pub estimate_m: Option<DVec3>,
    /// The estimate's sigma (m).
    pub estimate_sigma_m: f64,
    /// What the architecture is doing.
    pub phase: Phase,
    /// The tool path the planner currently intends (m).
    pub plan_m: Vec<DVec3>,
    /// The servo's current tool reference (m).
    pub reference_m: DVec3,
}

/// A camera frame as it reached the estimator.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct FrameEvent {
    /// Capture time (s).
    pub captured_s: f64,
    /// Arrival time (s).
    pub arrived_s: f64,
    /// Measured centre (m).
    pub measured_m: DVec3,
    /// Whether the architecture used it.
    pub used: bool,
}

/// A failed grasp.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GraspFailure {
    /// When it was detected (s).
    pub t_s: f64,
    /// What happened.
    pub outcome: GraspOutcome,
}

/// One run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Episode {
    /// The architecture.
    pub architecture: Architecture,
    /// Recorded instants.
    pub samples: Vec<EpisodeSample>,
    /// Camera frames.
    pub frames: Vec<FrameEvent>,
    /// Failed grasps.
    pub failures: Vec<GraspFailure>,
    /// When the jaws closed on the object for good (s).
    pub grasped_s: Option<f64>,
}

/// Top-down tool pose at `p`, the jaws closing along +x (across the belt).
fn tool_pose(p: DVec3) -> DAffine3 {
    let x = DVec3::X;
    let z = DVec3::NEG_Z;
    DAffine3 {
        matrix3: DMat3::from_cols(x, z.cross(x), z),
        translation: p,
    }
}

/// A standard normal sample (Box-Muller).
fn normal(rng: &mut SplitMix64) -> f64 {
    let u1 = rng.next_f64().max(1e-12);
    let u2 = rng.next_f64();
    (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
}

/// Minimum-jerk interpolation fraction at `s` in `[0, 1]`.
fn min_jerk(s: f64) -> f64 {
    let s = s.clamp(0.0, 1.0);
    s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)
}

/// The stop-and-go plan: a minimum-jerk move to the predicted intercept,
/// then a descent and a close riding the prediction, all fixed in advance.
#[derive(Clone, Debug)]
struct OpenLoopPlan {
    t0: f64,
    from: DVec3,
    move_s: f64,
    descend_s: f64,
    close_s: f64,
    estimate: MotionEstimate,
    t_est: f64,
}

impl OpenLoopPlan {
    fn predicted_xy(&self, t: f64) -> DVec3 {
        self.estimate.position_m + self.estimate.velocity_mps * (t - self.t_est)
    }

    fn reference(&self, t: f64, grasp_z: f64, hover_m: f64) -> DVec3 {
        let t_arrive = self.t0 + self.move_s;
        let hover = |t| self.predicted_xy(t) + DVec3::Z * (grasp_z + hover_m);
        if t <= t_arrive {
            let s = min_jerk((t - self.t0) / self.move_s);
            return self.from + (hover(t_arrive) - self.from) * s;
        }
        let d = ((t - t_arrive) / self.descend_s).clamp(0.0, 1.0);
        self.predicted_xy(t) + DVec3::Z * (grasp_z + hover_m * (1.0 - min_jerk(d)))
    }

    fn end_s(&self) -> f64 {
        self.t0 + self.move_s + self.descend_s + self.close_s
    }
}

/// Runs one episode of `architecture` on `cfg` with camera noise from
/// `seed`.
///
/// # Panics
///
/// If `cfg.start_q` does not fit `chain`.
#[must_use]
#[allow(clippy::too_many_lines)] // one loop per architecture, kept together
pub fn run_episode(
    chain: &SerialChain,
    cfg: &ReactiveConfig,
    architecture: Architecture,
    seed: u64,
) -> Episode {
    const TICK_S: f64 = 0.001;
    let obj = cfg.conveyor.object;
    let gr = cfg.gripper;
    let grasp_z = obj.top_z_m() - 0.03;
    let hover_z = grasp_z + cfg.hover_m;
    let mut rng = SplitMix64::new(seed);

    let ticks = |hz: f64| ((1.0 / hz) / TICK_S).round().max(1.0) as u64;
    let (cam_every, ctl_every, mpc_every) = (
        ticks(cfg.camera.rate_hz),
        ticks(cfg.control_hz),
        ticks(cfg.mpc_hz),
    );
    let rec_every = (cfg.record_every_s / TICK_S).round().max(1.0) as u64;
    let latency = (cfg.camera.latency_s / TICK_S).round() as u64;
    let ctl_dt = ctl_every as f64 * TICK_S;

    let mut q = cfg.start_q.clone();
    let mut tool = chain.end_effector(&q).translation;
    let mut tool_vel = DVec3::ZERO;
    // the belt runs along y: across it the object does not move
    let mut filter = MotionFilter::new([0.0, cfg.accel_sigma_mps2], [0.0, 0.3]);
    let mut in_flight: Vec<(u64, FrameEvent, f64)> = Vec::new();
    let mut episode = Episode {
        architecture,
        samples: Vec::new(),
        frames: Vec::new(),
        failures: Vec::new(),
        grasped_s: None,
    };
    let mut phase = Phase::Waiting;
    let mut phase_since = 0.0;
    let mut opening = gr.opening_m;
    let mut attached: Option<DVec3> = None; // object offset from the tool
    let mut mpc = TaskSpaceMpc::new(
        1.0 / cfg.mpc_hz,
        cfg.mpc_steps,
        cfg.tool_accel_mps2,
        cfg.tool_speed_mps,
    );
    mpc.velocity_weight = cfg.mpc_velocity_weight;
    mpc.effort_weight = cfg.mpc_effort_weight;
    let mut mpc_plan: Vec<MpcState> = vec![(tool, DVec3::ZERO)];
    let mut mpc_t0 = 0.0;
    let mut plan: Option<OpenLoopPlan> = None;
    let mut look_from = 0.0;
    let mut hold_at = tool;
    let mut recover_to = tool;
    let n_ticks = (cfg.time_limit_s / TICK_S).round() as u64;
    let mut reference = tool;

    let object_at = |t: f64, attached: Option<DVec3>, tool: DVec3| match attached {
        Some(off) => tool + off,
        None => cfg.conveyor.centre_at(t),
    };

    for tick in 0..=n_ticks {
        let t = tick as f64 * TICK_S;
        let obj_now = object_at(t, attached, tool);

        // perception: capture, and deliver what was captured `latency` ago
        if tick % cam_every == 0 && attached.is_none() {
            let range = (tool - obj_now).length();
            let sigma = cfg.camera.sigma_m(range);
            let measured =
                obj_now + DVec3::new(sigma * normal(&mut rng), sigma * normal(&mut rng), 0.0);
            let looking = phase == Phase::Looking && t >= look_from;
            let used = match architecture {
                Architecture::Streaming { .. } => true,
                Architecture::StopAndGo { .. } => looking,
            };
            in_flight.push((
                tick + latency,
                FrameEvent {
                    captured_s: t,
                    arrived_s: t + latency as f64 * TICK_S,
                    measured_m: measured,
                    used,
                },
                sigma,
            ));
        }
        while in_flight.first().is_some_and(|(due, _, _)| *due <= tick) {
            let (_, f, sigma) = in_flight.remove(0);
            if f.used {
                filter.update(f.captured_s, f.measured_m, sigma);
            }
            episode.frames.push(f);
        }

        let set_phase = |p: Phase, phase: &mut Phase, since: &mut f64| {
            *phase = p;
            *since = t;
        };

        // planning
        let plan_tick = match architecture {
            Architecture::Streaming { .. } => tick % mpc_every == 0,
            Architecture::StopAndGo { .. } => tick % ctl_every == 0,
        };
        if plan_tick && !matches!(phase, Phase::Done | Phase::TimedOut) {
            let est_now = filter.predict(t);
            let over = |est: &MotionEstimate| {
                let d = tool - est.position_m;
                d.x.hypot(d.y)
            };
            match architecture {
                Architecture::Streaming { descend_sigma_m } => {
                    if let Some(est) = est_now {
                        match phase {
                            Phase::Waiting => {
                                set_phase(Phase::Approaching, &mut phase, &mut phase_since)
                            }
                            Phase::Approaching
                                if est.sigma_m < descend_sigma_m
                                    && over(&est) < 0.01
                                    && (tool.z - hover_z).abs() < 0.02 =>
                            {
                                set_phase(Phase::Descending, &mut phase, &mut phase_since);
                            }
                            Phase::Descending if tool.z < grasp_z + 0.003 && over(&est) < 0.006 => {
                                set_phase(Phase::Closing, &mut phase, &mut phase_since);
                            }
                            Phase::Recovering if tool.z > hover_z - 0.01 => {
                                set_phase(Phase::Approaching, &mut phase, &mut phase_since);
                            }
                            _ => {}
                        }
                        let dt = mpc.dt_s;
                        let refs: Vec<MpcState> = (1..=mpc.steps)
                            .map(|k| {
                                let tk = t + k as f64 * dt;
                                let e = filter.predict(tk).expect("initialized");
                                let z = match phase {
                                    Phase::Descending => (hover_z
                                        - cfg.descend_mps * (tk - phase_since))
                                        .max(grasp_z),
                                    Phase::Closing => grasp_z,
                                    Phase::Lifting => grasp_z + cfg.lift_m,
                                    _ => hover_z,
                                };
                                let xy = if phase == Phase::Lifting {
                                    DVec3::new(tool.x, tool.y, 0.0)
                                } else {
                                    e.position_m
                                };
                                let mut v = if phase == Phase::Lifting {
                                    DVec3::ZERO
                                } else {
                                    e.velocity_mps
                                };
                                if phase == Phase::Descending && z > grasp_z {
                                    v.z = -cfg.descend_mps;
                                }
                                (DVec3::new(xy.x, xy.y, z), v)
                            })
                            .collect();
                        mpc_plan = mpc.solve(tool, tool_vel, &refs);
                        mpc_t0 = t;
                    }
                }
                Architecture::StopAndGo { look_s } => match phase {
                    Phase::Waiting => {
                        set_phase(Phase::Looking, &mut phase, &mut phase_since);
                        hold_at = tool;
                        look_from = t;
                    }
                    Phase::Looking => {
                        // wait for the arm to settle, then for the frames
                        // captured during the look to arrive
                        if tool_vel.length() > 0.01 {
                            look_from = t;
                        } else if t >= look_from + look_s + cfg.camera.latency_s {
                            if let Some(est) = filter.predict(t) {
                                let mut move_s = 0.2;
                                let hover = |ts: f64| {
                                    est.position_m
                                        + est.velocity_mps * (ts - t)
                                        + DVec3::Z * hover_z
                                };
                                while move_s < 4.0 {
                                    let d = (hover(t + move_s) - tool).length();
                                    if 1.875 * d / move_s <= cfg.tool_speed_mps
                                        && 5.774 * d / (move_s * move_s) <= cfg.tool_accel_mps2
                                    {
                                        break;
                                    }
                                    move_s += 0.02;
                                }
                                plan = Some(OpenLoopPlan {
                                    t0: t,
                                    from: tool,
                                    move_s,
                                    descend_s: cfg.hover_m / cfg.descend_mps,
                                    close_s: cfg.close_s,
                                    estimate: est,
                                    t_est: t,
                                });
                                set_phase(Phase::Approaching, &mut phase, &mut phase_since);
                            }
                        }
                    }
                    Phase::Approaching => {
                        let p = plan.as_ref().expect("plan");
                        if t >= p.t0 + p.move_s {
                            set_phase(Phase::Descending, &mut phase, &mut phase_since);
                        }
                    }
                    Phase::Descending => {
                        let p = plan.as_ref().expect("plan");
                        if t >= p.t0 + p.move_s + p.descend_s {
                            set_phase(Phase::Closing, &mut phase, &mut phase_since);
                        }
                    }
                    Phase::Recovering if tool.z > hover_z - 0.005 && tool_vel.length() < 0.01 => {
                        set_phase(Phase::Looking, &mut phase, &mut phase_since);
                        hold_at = tool;
                        look_from = t;
                    }
                    _ => {}
                },
            }
        }

        // contact: fingertips reaching the top face over the object
        if phase == Phase::Descending && tool.z <= obj.top_z_m() && attached.is_none() {
            let state = cfg.conveyor.state_at(t);
            let g = TopDownGrasp {
                x_m: tool.x,
                y_m: tool.y,
                yaw_rad: 0.0,
            };
            if let o @ GraspOutcome::LandsOnTop(_) = grasp_outcome(&obj, &gr, &state, &g) {
                episode.failures.push(GraspFailure { t_s: t, outcome: o });
                recover_to = DVec3::new(tool.x, tool.y, hover_z);
                set_phase(Phase::Recovering, &mut phase, &mut phase_since);
            }
        }
        // closing
        if phase == Phase::Closing {
            let s = ((t - phase_since) / cfg.close_s).min(1.0);
            opening = gr.opening_m + (obj.size_m.x - gr.opening_m) * s;
            if s >= 1.0 {
                let state = cfg.conveyor.state_at(t);
                let g = TopDownGrasp {
                    x_m: tool.x,
                    y_m: tool.y,
                    yaw_rad: 0.0,
                };
                match grasp_outcome(&obj, &gr, &state, &g) {
                    GraspOutcome::Holds { .. } => {
                        // the jaws centre the object across the closing axis
                        let c = cfg.conveyor.centre_at(t);
                        attached = Some(DVec3::new(0.0, c.y - tool.y, c.z - tool.z));
                        episode.grasped_s = Some(t);
                        recover_to = tool + DVec3::Z * cfg.lift_m;
                        set_phase(Phase::Lifting, &mut phase, &mut phase_since);
                    }
                    o => {
                        episode.failures.push(GraspFailure { t_s: t, outcome: o });
                        recover_to = DVec3::new(tool.x, tool.y, hover_z);
                        set_phase(Phase::Recovering, &mut phase, &mut phase_since);
                    }
                }
            }
        } else if phase == Phase::Recovering {
            opening = (opening + 0.4 * TICK_S).min(gr.opening_m);
        }
        if phase == Phase::Lifting && tool.z > recover_to.z - 0.005 {
            set_phase(Phase::Done, &mut phase, &mut phase_since);
        }
        if t >= cfg.time_limit_s && phase != Phase::Done {
            phase = Phase::TimedOut;
        }

        // control: servo to the current reference
        if tick % ctl_every == 0 {
            reference = match (architecture, phase) {
                (_, Phase::Recovering | Phase::Lifting | Phase::Done) => {
                    let to = recover_to;
                    let d = to - tool;
                    let step = cfg.tool_speed_mps * 0.5 * ctl_dt;
                    if d.length() < step {
                        to
                    } else {
                        tool + d.normalize() * step
                    }
                }
                (Architecture::Streaming { .. }, Phase::Waiting) => tool,
                (Architecture::Streaming { .. }, _) => {
                    let s = (t - mpc_t0) / mpc.dt_s;
                    let k = (s.floor() as usize).min(mpc_plan.len() - 1);
                    let k1 = (k + 1).min(mpc_plan.len() - 1);
                    let f = (s - k as f64).clamp(0.0, 1.0);
                    mpc_plan[k].0 + (mpc_plan[k1].0 - mpc_plan[k].0) * f
                }
                (Architecture::StopAndGo { .. }, Phase::Waiting | Phase::Looking) => hold_at,
                (Architecture::StopAndGo { .. }, _) => plan.as_ref().map_or(tool, |p| {
                    p.reference(t.min(p.end_s()), grasp_z, cfg.hover_m)
                }),
            };
            if let Ok(ik) = chain.solve_pose_ik(tool_pose(reference), &q, 20) {
                let lim = cfg.joint_speed_rps * ctl_dt;
                for (qi, ti) in q.iter_mut().zip(&ik.q) {
                    *qi += (ti - *qi).clamp(-lim, lim);
                }
            }
            let new_tool = chain.end_effector(&q).translation;
            tool_vel = (new_tool - tool) / ctl_dt;
            tool = new_tool;
        }

        if tick % rec_every == 0 {
            let est = filter.predict(t);
            let plan_m = match architecture {
                Architecture::Streaming { .. } => mpc_plan.iter().map(|s| s.0).collect(),
                Architecture::StopAndGo { .. } => plan
                    .as_ref()
                    .filter(|_| {
                        matches!(
                            phase,
                            Phase::Approaching | Phase::Descending | Phase::Closing
                        )
                    })
                    .map(|p| {
                        (0..=24)
                            .map(|k| {
                                let ts = p.t0 + (p.end_s() - p.t0) * f64::from(k) / 24.0;
                                p.reference(ts, grasp_z, cfg.hover_m)
                            })
                            .collect()
                    })
                    .unwrap_or_default(),
            };
            episode.samples.push(EpisodeSample {
                t_s: t,
                q: q.clone(),
                opening_m: opening,
                object_m: object_at(t, attached, tool),
                estimate_m: est.map(|e| e.position_m + DVec3::Z * obj.centre_z_m()),
                estimate_sigma_m: est.map_or(f64::INFINITY, |e| e.sigma_m),
                phase,
                plan_m,
                reference_m: reference,
            });
        }
        if matches!(phase, Phase::Done | Phase::TimedOut) && tick % rec_every == 0 {
            break;
        }
    }
    episode
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filter_tracks_a_constant_velocity_from_delayed_frames() {
        let mut f = MotionFilter::new([0.05; 2], [0.3; 2]);
        let mut rng = SplitMix64::new(1);
        for k in 0..60 {
            let t = f64::from(k) / 30.0;
            let truth = DVec3::new(0.4, -0.5 + 0.15 * t, 0.0);
            let z = truth + DVec3::new(0.003 * normal(&mut rng), 0.003 * normal(&mut rng), 0.0);
            f.update(t, z, 0.003);
        }
        let e = f.predict(2.0 + 0.06).expect("initialized");
        let truth = DVec3::new(0.4, -0.5 + 0.15 * 2.06, 0.0);
        assert!(e.position_m.distance(truth) < 0.005, "{e:?}");
        assert!((e.velocity_mps.y - 0.15).abs() < 0.02, "{e:?}");
    }

    #[test]
    fn mpc_tracks_a_moving_reference_within_its_limits() {
        let mut mpc = TaskSpaceMpc::new(0.02, 15, 3.0, 0.6);
        let (mut p, mut v) = (DVec3::ZERO, DVec3::ZERO);
        let target = |t: f64| DVec3::new(0.2, 0.1 * t, 0.0);
        for k in 0..150 {
            let t = f64::from(k) * 0.02;
            let refs: Vec<MpcState> = (1..=15)
                .map(|j| (target(t + f64::from(j) * 0.02), DVec3::new(0.0, 0.1, 0.0)))
                .collect();
            let plan = mpc.solve(p, v, &refs);
            let dv = plan[1].1 - v;
            assert!(dv.abs().max_element() <= 3.0 * 0.02 + 1e-9);
            (p, v) = plan[1];
            assert!(v.abs().max_element() < 0.7);
        }
        assert!(p.distance(target(3.0)) < 0.003, "{p:?}");
    }
}
