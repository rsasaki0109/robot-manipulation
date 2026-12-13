//! Active grasping: a belief over where a bar-shaped object lies and where
//! its mass sits, sharpened by what the gripper feels when a grasp goes
//! wrong.
//!
//! The camera gives a pose estimate; the mass distribution is invisible to
//! it. [`ObjectBelief`] is a particle filter over [`ObjectState`] (planar
//! pose plus the centre of mass along the bar). A top-down parallel-jaw
//! grasp is chosen by its success probability under the belief
//! ([`ObjectBelief::best_grasp`]); what happens when it runs is
//! [`grasp_outcome`], a quasi-static contact model, and each outcome is an
//! observation:
//!
//! - a finger lands on the top face: that point is over the object, and the
//!   other finger's point is not ([`ObjectBelief::observe_over`],
//!   [`ObjectBelief::observe_clear`]);
//! - the jaws close on air: the jaw line is clear of the object;
//! - the jaws close on the bar: they square it up and centre it between the
//!   fingers ([`ObjectBelief::observe_jaws_aligned`]), and lifting reads the
//!   wrist torque, which is the lever arm to the centre of mass
//!   ([`ObjectBelief::observe_wrist_torque`]).
//!
//! The same model scores grasps against the belief and, applied to a
//! hidden true state, stands in for the world in simulation.

use glam::DVec3;
use robot_foresight::SplitMix64;
use serde::{Deserialize, Serialize};

const GRAVITY: f64 = 9.81;

/// A box-shaped object resting on a horizontal surface, long along its
/// local y axis.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct BarObject {
    /// Width (local x), length (local y) and height (m).
    pub size_m: DVec3,
    /// Height of the surface it rests on (m).
    pub base_z_m: f64,
    /// Mass (kg).
    pub mass_kg: f64,
}

impl BarObject {
    /// Height of the top face (m).
    #[must_use]
    pub fn top_z_m(&self) -> f64 {
        self.base_z_m + self.size_m.z
    }

    /// Height of the centre (m).
    #[must_use]
    pub fn centre_z_m(&self) -> f64 {
        self.base_z_m + 0.5 * self.size_m.z
    }
}

/// Where the object is and where its mass sits.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ObjectState {
    /// Centre x (m).
    pub x_m: f64,
    /// Centre y (m).
    pub y_m: f64,
    /// Rotation about +z of the object's local axes (rad).
    pub yaw_rad: f64,
    /// Centre of mass along the local y axis, from the centre (m).
    pub com_m: f64,
}

impl ObjectState {
    /// The local x axis (across the bar), horizontal.
    #[must_use]
    pub fn across(&self) -> DVec3 {
        DVec3::new(self.yaw_rad.cos(), self.yaw_rad.sin(), 0.0)
    }

    /// The local y axis (along the bar), horizontal.
    #[must_use]
    pub fn along(&self) -> DVec3 {
        DVec3::new(-self.yaw_rad.sin(), self.yaw_rad.cos(), 0.0)
    }

    /// Centre at height `z_m`.
    #[must_use]
    pub fn centre(&self, z_m: f64) -> DVec3 {
        DVec3::new(self.x_m, self.y_m, z_m)
    }

    /// The centre of mass at height `z_m`.
    #[must_use]
    pub fn com_point(&self, z_m: f64) -> DVec3 {
        self.centre(z_m) + self.along() * self.com_m
    }

    /// `p`'s horizontal coordinates in the object frame: (across, along).
    #[must_use]
    pub fn local(&self, p: DVec3) -> (f64, f64) {
        let d = DVec3::new(p.x - self.x_m, p.y - self.y_m, 0.0);
        (d.dot(self.across()), d.dot(self.along()))
    }

    /// Signed horizontal distance (m) from `p` to the footprint grown by
    /// `grow_m`: negative inside.
    #[must_use]
    pub fn footprint_distance(&self, object: &BarObject, p: DVec3, grow_m: f64) -> f64 {
        let (u, v) = self.local(p);
        let du = u.abs() - (0.5 * object.size_m.x + grow_m);
        let dv = v.abs() - (0.5 * object.size_m.y + grow_m);
        if du > 0.0 || dv > 0.0 {
            du.max(0.0).hypot(dv.max(0.0))
        } else {
            du.max(dv)
        }
    }
}

/// A two-finger parallel gripper.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ParallelGripper {
    /// Distance (m) between the finger axes when open.
    pub opening_m: f64,
    /// Finger radius (m).
    pub finger_radius_m: f64,
    /// Largest torque (N m) about the closing axis the grip holds before the
    /// object turns between the fingers.
    pub slip_torque_nm: f64,
}

impl Default for ParallelGripper {
    fn default() -> Self {
        Self {
            opening_m: 0.10,
            finger_radius_m: 0.009,
            slip_torque_nm: 0.15,
        }
    }
}

/// A top-down grasp: the tool comes straight down to the object's centre
/// height at `(x, y)`, the jaws closing along `yaw`'s horizontal axis.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct TopDownGrasp {
    /// Tool x (m).
    pub x_m: f64,
    /// Tool y (m).
    pub y_m: f64,
    /// Direction of the closing axis about +z (rad).
    pub yaw_rad: f64,
}

impl TopDownGrasp {
    /// Unit closing axis.
    #[must_use]
    pub fn closing_axis(&self) -> DVec3 {
        DVec3::new(self.yaw_rad.cos(), self.yaw_rad.sin(), 0.0)
    }

    /// The two fingertips of the open gripper at height `z_m`.
    #[must_use]
    pub fn fingertips(&self, gripper: &ParallelGripper, z_m: f64) -> [DVec3; 2] {
        let c = DVec3::new(self.x_m, self.y_m, z_m);
        let h = self.closing_axis() * (0.5 * gripper.opening_m);
        [c - h, c + h]
    }
}

/// What a top-down grasp does to an object in a given state.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum GraspOutcome {
    /// Fingertip 0 or 1 comes down on the top face.
    LandsOnTop(usize),
    /// The jaws close without touching the object.
    Misses,
    /// The jaws close on the object, which turns between them when lifted:
    /// the weight's torque about the closing axis is above the slip limit.
    Slips {
        /// Wrist torque about the closing axis while lifting (N m).
        torque_nm: f64,
    },
    /// The object comes up with the gripper.
    Holds {
        /// Wrist torque about the closing axis while lifting (N m).
        torque_nm: f64,
    },
}

impl GraspOutcome {
    /// Whether the object is lifted.
    #[must_use]
    pub fn holds(&self) -> bool {
        matches!(self, Self::Holds { .. })
    }
}

/// Largest angle (rad) between the closing axis and the bar's across axis
/// at which the jaws still square the bar up instead of jamming on corners.
pub const MAX_JAW_MISALIGNMENT_RAD: f64 = 0.35;

/// Wraps an angle into `(-pi/2, pi/2]`: a bar's across axis and its
/// reverse are the same closing direction.
fn half_turn(a: f64) -> f64 {
    let mut a = a.rem_euclid(std::f64::consts::PI);
    if a > std::f64::consts::FRAC_PI_2 {
        a -= std::f64::consts::PI;
    }
    a
}

/// Torque (N m) about `g`'s closing axis from the weight of an object in
/// `state`, the tool at its centre height.
#[must_use]
pub fn wrist_torque(object: &BarObject, state: &ObjectState, g: &TopDownGrasp) -> f64 {
    let lever = state.com_point(0.0) - DVec3::new(g.x_m, g.y_m, 0.0);
    let weight = DVec3::new(0.0, 0.0, -object.mass_kg * GRAVITY);
    lever.cross(weight).dot(g.closing_axis())
}

/// The quasi-static outcome of `g` on an object in `state`.
///
/// Coming down, a fingertip whose disc overlaps the footprint lands on the
/// top face. Otherwise the jaws close: they catch the object when the tool
/// point is over it and the closing axis is within
/// [`MAX_JAW_MISALIGNMENT_RAD`] of the across axis, and then hold or slip by
/// the weight's torque about the closing axis.
#[must_use]
pub fn grasp_outcome(
    object: &BarObject,
    gripper: &ParallelGripper,
    state: &ObjectState,
    g: &TopDownGrasp,
) -> GraspOutcome {
    for (i, tip) in g.fingertips(gripper, 0.0).iter().enumerate() {
        if state.footprint_distance(object, *tip, gripper.finger_radius_m) < 0.0 {
            return GraspOutcome::LandsOnTop(i);
        }
    }
    let centre = DVec3::new(g.x_m, g.y_m, 0.0);
    let misaligned = half_turn(g.yaw_rad - state.yaw_rad).abs() > MAX_JAW_MISALIGNMENT_RAD;
    if misaligned || state.footprint_distance(object, centre, 0.0) >= 0.0 {
        return GraspOutcome::Misses;
    }
    let torque_nm = wrist_torque(object, state, g);
    if torque_nm.abs() > gripper.slip_torque_nm {
        GraspOutcome::Slips { torque_nm }
    } else {
        GraspOutcome::Holds { torque_nm }
    }
}

/// The state after the jaws of `g` close on an object in `state`: squared
/// up to the closing axis and centred between the fingers, its position
/// along the bar unchanged.
#[must_use]
pub fn aligned_by_jaws(state: &ObjectState, g: &TopDownGrasp) -> ObjectState {
    let (_, v) = state.local(DVec3::new(g.x_m, g.y_m, 0.0));
    // keep the bar's own +y direction (the side its mass is on)
    let yaw = state.yaw_rad + half_turn(g.yaw_rad - state.yaw_rad);
    let mut out = ObjectState {
        yaw_rad: yaw,
        ..*state
    };
    let c = DVec3::new(g.x_m, g.y_m, 0.0) - out.along() * v;
    out.x_m = c.x;
    out.y_m = c.y;
    out
}

/// A particle belief over [`ObjectState`].
#[derive(Clone, Debug)]
pub struct ObjectBelief {
    /// The object's shape and mass.
    pub object: BarObject,
    /// The gripper.
    pub gripper: ParallelGripper,
    particles: Vec<ObjectState>,
    weights: Vec<f64>,
    rng: SplitMix64,
}

impl ObjectBelief {
    /// `n` particles drawn from independent normals about `mean` with
    /// per-field standard deviations `sigma`.
    #[must_use]
    pub fn gaussian(
        object: BarObject,
        gripper: ParallelGripper,
        mean: ObjectState,
        sigma: ObjectState,
        n: usize,
        seed: u64,
    ) -> Self {
        let mut rng = SplitMix64::new(seed);
        let particles = (0..n)
            .map(|_| ObjectState {
                x_m: mean.x_m + sigma.x_m * normal(&mut rng),
                y_m: mean.y_m + sigma.y_m * normal(&mut rng),
                yaw_rad: mean.yaw_rad + sigma.yaw_rad * normal(&mut rng),
                com_m: mean.com_m + sigma.com_m * normal(&mut rng),
            })
            .collect();
        Self {
            object,
            gripper,
            particles,
            weights: vec![1.0 / n as f64; n],
            rng,
        }
    }

    /// The particles.
    #[must_use]
    pub fn particles(&self) -> &[ObjectState] {
        &self.particles
    }

    /// The particles' weights, summing to one.
    #[must_use]
    pub fn weights(&self) -> &[f64] {
        &self.weights
    }

    /// Weighted mean.
    #[must_use]
    pub fn mean(&self) -> ObjectState {
        let mut m = ObjectState::default();
        for (p, w) in self.particles.iter().zip(&self.weights) {
            m.x_m += w * p.x_m;
            m.y_m += w * p.y_m;
            m.yaw_rad += w * p.yaw_rad;
            m.com_m += w * p.com_m;
        }
        m
    }

    /// Weighted per-field standard deviation.
    #[must_use]
    pub fn std_dev(&self) -> ObjectState {
        let m = self.mean();
        let mut s = ObjectState::default();
        for (p, w) in self.particles.iter().zip(&self.weights) {
            s.x_m += w * (p.x_m - m.x_m).powi(2);
            s.y_m += w * (p.y_m - m.y_m).powi(2);
            s.yaw_rad += w * (p.yaw_rad - m.yaw_rad).powi(2);
            s.com_m += w * (p.com_m - m.com_m).powi(2);
        }
        ObjectState {
            x_m: s.x_m.sqrt(),
            y_m: s.y_m.sqrt(),
            yaw_rad: s.yaw_rad.sqrt(),
            com_m: s.com_m.sqrt(),
        }
    }

    /// Weighted mean of the particles' centres of mass, at height `z_m`.
    #[must_use]
    pub fn mean_com_point(&self, z_m: f64) -> DVec3 {
        self.particles
            .iter()
            .zip(&self.weights)
            .map(|(p, w)| p.com_point(z_m) * *w)
            .sum()
    }

    /// Root-mean-square distance (m) of the particle centres from their
    /// mean.
    #[must_use]
    pub fn position_spread_m(&self) -> f64 {
        let s = self.std_dev();
        s.x_m.hypot(s.y_m)
    }

    /// Probability that `g` lifts the object.
    #[must_use]
    pub fn success_probability(&self, g: &TopDownGrasp) -> f64 {
        self.particles
            .iter()
            .zip(&self.weights)
            .filter(|(p, _)| grasp_outcome(&self.object, &self.gripper, p, g).holds())
            .map(|(_, w)| w)
            .sum()
    }

    /// The most likely to succeed of the grasps across the mean bar, every
    /// `step_m` along it; ties go to the one nearest the mean centre of
    /// mass.
    #[must_use]
    pub fn best_grasp(&self, step_m: f64) -> (TopDownGrasp, f64) {
        let m = self.mean();
        let half = 0.5 * self.object.size_m.y;
        let n = (half / step_m).floor() as i64;
        let mut best: Option<(TopDownGrasp, f64, f64)> = None;
        for k in -n..=n {
            let s = k as f64 * step_m;
            let c = m.centre(0.0) + m.along() * s;
            let g = TopDownGrasp {
                x_m: c.x,
                y_m: c.y,
                yaw_rad: m.yaw_rad,
            };
            let p = self.success_probability(&g);
            let off = (s - m.com_m).abs();
            let better = best.is_none_or(|(_, bp, boff)| {
                p > bp + 1e-9 || ((p - bp).abs() <= 1e-9 && off < boff)
            });
            if better {
                best = Some((g, p, off));
            }
        }
        let (g, p, _) = best.expect("at least one grasp");
        (g, p)
    }

    /// A fingertip disc at `p` came to rest on the top face: it overlaps
    /// the footprint, to within `sigma_m`.
    pub fn observe_over(&mut self, p: DVec3, sigma_m: f64) {
        let (o, r) = (self.object, self.gripper.finger_radius_m);
        self.reweight(|s| {
            let d = s.footprint_distance(&o, p, r);
            if d < 0.0 {
                1.0
            } else {
                (-0.5 * (d / sigma_m).powi(2)).exp()
            }
        });
    }

    /// A fingertip disc at `p` came down past the top face untouched: it
    /// is clear of the footprint, to within `sigma_m`.
    pub fn observe_clear(&mut self, p: DVec3, sigma_m: f64) {
        let (o, r) = (self.object, self.gripper.finger_radius_m);
        self.reweight(|s| {
            let d = s.footprint_distance(&o, p, r);
            if d >= 0.0 {
                1.0
            } else {
                (-0.5 * (d / sigma_m).powi(2)).exp()
            }
        });
    }

    /// The jaws of `g` closed on the object: every particle is squared up
    /// and centred ([`aligned_by_jaws`]); particles in which they would not
    /// have caught it are dropped.
    pub fn observe_jaws_aligned(&mut self, g: &TopDownGrasp) {
        let (o, gr) = (self.object, self.gripper);
        self.reweight(|s| {
            if matches!(
                grasp_outcome(&o, &gr, s, g),
                GraspOutcome::Slips { .. } | GraspOutcome::Holds { .. }
            ) {
                1.0
            } else {
                1e-6
            }
        });
        for p in &mut self.particles {
            *p = aligned_by_jaws(p, g);
        }
    }

    /// Lifting with `g` read `torque_nm` about the closing axis, with noise
    /// `sigma_nm`.
    pub fn observe_wrist_torque(&mut self, g: &TopDownGrasp, torque_nm: f64, sigma_nm: f64) {
        let o = self.object;
        self.reweight(|s| (-0.5 * ((wrist_torque(&o, s, g) - torque_nm) / sigma_nm).powi(2)).exp());
    }

    /// Effective sample size.
    #[must_use]
    pub fn effective_sample_size(&self) -> f64 {
        1.0 / self.weights.iter().map(|w| w * w).sum::<f64>()
    }

    fn reweight(&mut self, likelihood: impl Fn(&ObjectState) -> f64) {
        for (p, w) in self.particles.iter().zip(&mut self.weights) {
            *w *= likelihood(p);
        }
        let total: f64 = self.weights.iter().sum();
        if total.is_nan() || total <= 0.0 || total.is_infinite() {
            // the observation contradicts every particle: keep the old belief
            let n = self.weights.len() as f64;
            self.weights.iter_mut().for_each(|w| *w = 1.0 / n);
            return;
        }
        self.weights.iter_mut().for_each(|w| *w /= total);
        if self.effective_sample_size() < 0.5 * self.particles.len() as f64 {
            self.resample();
        }
    }

    /// Systematic resampling, then a small jitter so that copies spread out.
    fn resample(&mut self) {
        let n = self.particles.len();
        let start = self.rng.next_f64() / n as f64;
        let mut out = Vec::with_capacity(n);
        let (mut i, mut acc) = (0, self.weights[0]);
        for k in 0..n {
            let u = start + k as f64 / n as f64;
            while u > acc && i + 1 < n {
                i += 1;
                acc += self.weights[i];
            }
            let mut p = self.particles[i];
            p.x_m += 0.001 * normal(&mut self.rng);
            p.y_m += 0.001 * normal(&mut self.rng);
            p.yaw_rad += 0.005 * normal(&mut self.rng);
            p.com_m += 0.002 * normal(&mut self.rng);
            out.push(p);
        }
        self.particles = out;
        self.weights = vec![1.0 / n as f64; n];
    }
}

/// A standard normal sample (Box-Muller).
fn normal(rng: &mut SplitMix64) -> f64 {
    let u1 = rng.next_f64().max(1e-12);
    let u2 = rng.next_f64();
    (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bar() -> BarObject {
        BarObject {
            size_m: DVec3::new(0.05, 0.26, 0.08),
            base_z_m: 0.10,
            mass_kg: 0.6,
        }
    }

    #[test]
    fn outcome_follows_the_geometry_and_the_lever_arm() {
        let (o, gr) = (bar(), ParallelGripper::default());
        let s = ObjectState {
            com_m: 0.07,
            ..ObjectState::default()
        };
        let at = |x, y| TopDownGrasp {
            x_m: x,
            y_m: y,
            yaw_rad: 0.0,
        };
        assert_eq!(
            grasp_outcome(&o, &gr, &s, &at(0.04, 0.0)),
            GraspOutcome::LandsOnTop(0)
        );
        assert_eq!(
            grasp_outcome(&o, &gr, &s, &at(-0.04, 0.0)),
            GraspOutcome::LandsOnTop(1)
        );
        assert_eq!(
            grasp_outcome(&o, &gr, &s, &at(0.0, 0.2)),
            GraspOutcome::Misses
        );
        assert!(matches!(
            grasp_outcome(&o, &gr, &s, &at(0.0, 0.0)),
            GraspOutcome::Slips { .. }
        ));
        let GraspOutcome::Holds { torque_nm } = grasp_outcome(&o, &gr, &s, &at(0.0, 0.07)) else {
            panic!("grasp over the centre of mass holds");
        };
        assert!(torque_nm.abs() < 1e-9);
    }

    #[test]
    fn touch_then_torque_find_the_object_and_its_mass() {
        let (o, gr) = (bar(), ParallelGripper::default());
        let truth = ObjectState {
            x_m: 0.027,
            y_m: -0.01,
            yaw_rad: 0.08,
            com_m: 0.07,
        };
        let mut b = ObjectBelief::gaussian(
            o,
            gr,
            ObjectState::default(),
            ObjectState {
                x_m: 0.022,
                y_m: 0.015,
                yaw_rad: 0.12,
                com_m: 0.06,
            },
            400,
            7,
        );
        let mut truth_now = truth;
        let mut attempts = 0;
        loop {
            attempts += 1;
            assert!(attempts <= 5, "no grasp within five attempts");
            let (g, _) = b.best_grasp(0.005);
            match grasp_outcome(&o, &gr, &truth_now, &g) {
                GraspOutcome::LandsOnTop(i) => {
                    let tips = g.fingertips(&gr, 0.0);
                    b.observe_over(tips[i], 0.002);
                    b.observe_clear(tips[1 - i], 0.002);
                }
                GraspOutcome::Misses => {
                    for t in g.fingertips(&gr, 0.0) {
                        b.observe_clear(t, 0.002);
                    }
                }
                GraspOutcome::Slips { torque_nm } => {
                    truth_now = aligned_by_jaws(&truth_now, &g);
                    b.observe_jaws_aligned(&g);
                    b.observe_wrist_torque(&g, torque_nm, 0.02);
                }
                GraspOutcome::Holds { .. } => break,
            }
        }
        assert!(attempts >= 2, "the camera estimate alone should not do");
        // the torque fixes where the mass is in the world, not along the bar:
        // the bar's own position along its axis was never felt
        let truth_com = truth_now.com_point(0.0);
        assert!(b.mean_com_point(0.0).distance(truth_com) < 0.01);
    }
}
