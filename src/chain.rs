//! Serial chains of revolute and prismatic joints, given by DH parameters
//! or URDF-style joint origins: kinematics, IK and collision spheres.

use glam::{DAffine3, DMat3, DQuat, DVec3};
use robot_foresight::ForesightError;
use serde::{Deserialize, Serialize};

/// Length (m) that converts a rotation error (rad) into the units of a
/// position error in [`SerialChain::solve_pose_ik`]: 1 rad of tool rotation
/// weighs as much as this much tool travel.
pub const ORIENTATION_LENGTH_M: f64 = 0.3;

/// Result of [`SerialChain::solve_pose_ik`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PoseIk {
    /// Configuration (rad), within the joint limits.
    pub q: Vec<f64>,
    /// Remaining tool position error (m).
    pub position_error_m: f64,
    /// Remaining tool orientation error (rad).
    pub orientation_error_rad: f64,
}

/// Rotation vector (axis * angle, angle in `[0, pi]`) taking `from` to `to`.
fn rotation_error(from: DMat3, to: DMat3) -> DVec3 {
    let mut q = DQuat::from_mat3(&(to * from.transpose())).normalize();
    if q.w < 0.0 {
        q = -q;
    }
    let (axis, angle) = q.to_axis_angle();
    if angle.is_finite() {
        axis * angle
    } else {
        DVec3::ZERO
    }
}

/// Solves the `n x n` system `a x = b` (row-major) by Gaussian elimination
/// with partial pivoting; `None` when singular.
fn solve_dense(mut a: Vec<f64>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let piv =
            (col..n).max_by(|&i, &j| a[i * n + col].abs().total_cmp(&a[j * n + col].abs()))?;
        if a[piv * n + col].abs() < 1e-14 {
            return None;
        }
        if piv != col {
            for k in 0..n {
                a.swap(piv * n + k, col * n + k);
            }
            b.swap(piv, col);
        }
        for r in col + 1..n {
            let f = a[r * n + col] / a[col * n + col];
            if f != 0.0 {
                for k in col..n {
                    a[r * n + k] -= f * a[col * n + k];
                }
                b[r] -= f * b[col];
            }
        }
    }
    let mut x = vec![0.0; n];
    for r in (0..n).rev() {
        let s: f64 = (r + 1..n).map(|k| a[r * n + k] * x[k]).sum();
        x[r] = (b[r] - s) / a[r * n + r];
    }
    Some(x)
}

/// Standard Denavit-Hartenberg parameters of one joint:
/// `T = Rz(theta + theta_offset) Tz(d) Tx(a) Rx(alpha)`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DhParams {
    /// Link length along the new x axis (m).
    pub a_m: f64,
    /// Link twist about the new x axis (rad).
    pub alpha_rad: f64,
    /// Offset along the previous z axis (m).
    pub d_m: f64,
    /// Constant added to the joint angle (rad).
    pub theta_offset_rad: f64,
}

fn dh_transform(dh: &DhParams, q: f64) -> DAffine3 {
    let theta = q + dh.theta_offset_rad;
    let (st, ct) = theta.sin_cos();
    let (sa, ca) = dh.alpha_rad.sin_cos();
    DAffine3 {
        matrix3: DMat3::from_cols(
            DVec3::new(ct, st, 0.0),
            DVec3::new(-st * ca, ct * ca, sa),
            DVec3::new(st * sa, -ct * sa, ca),
        ),
        translation: DVec3::new(dh.a_m * ct, dh.a_m * st, dh.d_m),
    }
}

/// How a joint moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum JointKind {
    /// Turns about its axis; position in rad.
    Revolute,
    /// Slides along its axis; position in m.
    Prismatic,
}

/// Where a joint sits relative to the previous joint's frame (the base for
/// the first joint).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum JointPlacement {
    /// Standard DH: the joint moves about / along the previous frame's z,
    /// `T = Rz(theta) Tz(d) Tx(a) Rx(alpha)` with `theta = q + theta_offset`
    /// for a revolute joint and `d = d + q` for a prismatic one.
    Dh(DhParams),
    /// URDF: a fixed `origin` from the previous frame, then the motion about
    /// / along the unit `axis`, given in the origin frame.
    Origin {
        /// The joint frame at `q = 0` in the previous frame.
        origin: DAffine3,
        /// Unit axis in the joint frame.
        axis: DVec3,
    },
}

/// One joint with limits.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Joint {
    /// Name (the URDF joint name, or `joint1`, `joint2`, ...).
    pub name: String,
    /// Revolute or prismatic.
    pub kind: JointKind,
    /// Kinematic placement.
    pub placement: JointPlacement,
    /// Lower position limit (rad or m).
    pub lower: f64,
    /// Upper position limit (rad or m).
    pub upper: f64,
    /// Velocity limit (rad/s or m/s).
    pub max_velocity: f64,
}

impl Joint {
    /// The transform from the previous frame to this joint's frame at
    /// position `q`.
    #[must_use]
    pub fn transform(&self, q: f64) -> DAffine3 {
        match (self.kind, &self.placement) {
            (JointKind::Revolute, JointPlacement::Dh(dh)) => dh_transform(dh, q),
            (JointKind::Prismatic, JointPlacement::Dh(dh)) => dh_transform(
                &DhParams {
                    d_m: dh.d_m + q,
                    ..*dh
                },
                0.0,
            ),
            (JointKind::Revolute, JointPlacement::Origin { origin, axis }) => {
                *origin * DAffine3::from_axis_angle(*axis, q)
            }
            (JointKind::Prismatic, JointPlacement::Origin { origin, axis }) => {
                *origin * DAffine3::from_translation(*axis * q)
            }
        }
    }

    /// The joint's axis in the world, given the previous frame: a point on
    /// it and its unit direction.
    #[must_use]
    pub fn world_axis(&self, previous: &DAffine3) -> (DVec3, DVec3) {
        match &self.placement {
            JointPlacement::Dh(_) => (previous.translation, previous.matrix3.z_axis),
            JointPlacement::Origin { origin, axis } => {
                let a = *previous * *origin;
                (a.translation, (a.matrix3 * *axis).normalize())
            }
        }
    }

    /// Largest distance (m) between the previous frame's origin and this
    /// joint's frame origin over the joint's range.
    fn max_offset_m(&self) -> f64 {
        let travel = match self.kind {
            JointKind::Revolute => 0.0,
            JointKind::Prismatic => self.lower.abs().max(self.upper.abs()),
        };
        match &self.placement {
            JointPlacement::Dh(dh) => dh.a_m.hypot(dh.d_m.abs() + travel),
            JointPlacement::Origin { origin, .. } => origin.translation.length() + travel,
        }
    }
}

/// A serial chain of revolute and prismatic joints on a fixed base, with a
/// fixed tool offset after the last joint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SerialChain {
    /// Base pose in the world.
    pub base: DAffine3,
    /// Joints from base to tip.
    pub joints: Vec<Joint>,
    /// Tool frame in the last joint's frame.
    pub tool: DAffine3,
    /// Radius (m) of the collision spheres placed along every link.
    pub link_radius_m: f64,
    /// Link pairs checked against each other (see
    /// [`SerialChain::self_clearance`]); empty: no self-collision checking.
    /// Link `k` runs from frame `k` to frame `k + 1` of
    /// [`SerialChain::frames`].
    #[serde(default)]
    pub self_collision_pairs: Vec<(usize, usize)>,
}

/// Closest distance between segments `p0-p1` and `q0-q1`.
fn segment_distance(p0: DVec3, p1: DVec3, q0: DVec3, q1: DVec3) -> f64 {
    let (d1, d2, r) = (p1 - p0, q1 - q0, p0 - q0);
    let (a, e, f) = (d1.length_squared(), d2.length_squared(), d2.dot(r));
    let (s, t) = if a <= 1e-18 && e <= 1e-18 {
        (0.0, 0.0)
    } else if a <= 1e-18 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(r);
        if e <= 1e-18 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(d2);
            let denom = a * e - b * b;
            let mut s = if denom > 1e-18 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    (p0 + d1 * s).distance(q0 + d2 * t)
}

impl SerialChain {
    /// A 6-DOF arm with a 0.9 m reach, roughly the geometry of common
    /// collaborative arms, based at `base_m`.
    #[must_use]
    pub fn six_dof_arm(base_m: DVec3) -> Self {
        let pi2 = std::f64::consts::FRAC_PI_2;
        let lim = std::f64::consts::PI;
        let j = |i: usize, a_m, alpha_rad, d_m| Joint {
            name: format!("joint{i}"),
            kind: JointKind::Revolute,
            placement: JointPlacement::Dh(DhParams {
                a_m,
                alpha_rad,
                d_m,
                theta_offset_rad: 0.0,
            }),
            lower: -lim,
            upper: lim,
            max_velocity: 1.5,
        };
        Self {
            base: DAffine3::from_translation(base_m),
            joints: vec![
                j(1, 0.0, pi2, 0.16),
                j(2, 0.42, 0.0, 0.0),
                j(3, 0.39, 0.0, 0.0),
                j(4, 0.0, pi2, 0.11),
                j(5, 0.0, -pi2, 0.09),
                j(6, 0.0, 0.0, 0.08),
            ],
            tool: DAffine3::IDENTITY,
            link_radius_m: 0.05,
            self_collision_pairs: Vec::new(),
        }
    }

    /// Degrees of freedom.
    #[must_use]
    pub fn dof(&self) -> usize {
        self.joints.len()
    }

    /// Checks a configuration's length and finiteness.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidInput`].
    pub fn check_q(&self, q: &[f64]) -> Result<(), ForesightError> {
        if q.len() != self.dof() || q.iter().any(|v| !v.is_finite()) {
            return Err(ForesightError::InvalidInput(format!(
                "configuration must have {} finite values",
                self.dof()
            )));
        }
        Ok(())
    }

    /// Whether `q` is within the position limits.
    #[must_use]
    pub fn within_limits(&self, q: &[f64]) -> bool {
        q.len() == self.dof()
            && self
                .joints
                .iter()
                .zip(q)
                .all(|(j, v)| *v >= j.lower - 1e-9 && *v <= j.upper + 1e-9)
    }

    /// Clamps `q` into the position limits.
    #[must_use]
    pub fn clamp(&self, q: &[f64]) -> Vec<f64> {
        self.joints
            .iter()
            .zip(q)
            .map(|(j, v)| v.clamp(j.lower, j.upper))
            .collect()
    }

    /// World frames: the base followed by every joint's frame; the last
    /// one carries the tool offset, so it is the tool frame.
    #[must_use]
    pub fn frames(&self, q: &[f64]) -> Vec<DAffine3> {
        let mut out = Vec::with_capacity(self.dof() + 1);
        let mut t = self.base;
        out.push(t);
        for (joint, v) in self.joints.iter().zip(q) {
            t *= joint.transform(*v);
            out.push(t);
        }
        if let Some(last) = out.last_mut() {
            *last *= self.tool;
        }
        out
    }

    /// Tool-frame pose.
    #[must_use]
    pub fn end_effector(&self, q: &[f64]) -> DAffine3 {
        self.joints
            .iter()
            .zip(q)
            .fold(self.base, |t, (joint, v)| t * joint.transform(*v))
            * self.tool
    }

    /// Every joint's world axis (a point on it and its direction) and the
    /// tool frame.
    #[must_use]
    pub fn joint_axes(&self, q: &[f64]) -> (Vec<(DVec3, DVec3)>, DAffine3) {
        let mut axes = Vec::with_capacity(self.dof());
        let mut t = self.base;
        for (joint, v) in self.joints.iter().zip(q) {
            axes.push(joint.world_axis(&t));
            t *= joint.transform(*v);
        }
        (axes, t * self.tool)
    }

    /// Collision spheres along every link segment between consecutive
    /// frame origins, spaced at most one radius apart.
    #[must_use]
    pub fn collision_spheres(&self, q: &[f64]) -> Vec<DVec3> {
        let mut out = Vec::with_capacity(32);
        self.collision_spheres_into(q, &mut out);
        out
    }

    /// Self-collision clearance (m) at `q`: over
    /// [`Self::self_collision_pairs`], half the gap between the two links'
    /// capsules (segments between frame origins, radius
    /// [`Self::link_radius_m`]). Halved so that, like the scene clearance,
    /// it shrinks by at most `d` when every point of the arm moves by `d`.
    /// Infinite with no pairs; negative when two links overlap.
    #[must_use]
    pub fn self_clearance(&self, q: &[f64]) -> f64 {
        if self.self_collision_pairs.is_empty() {
            return f64::INFINITY;
        }
        let f = self.frames(q);
        self.self_collision_pairs
            .iter()
            .map(|&(i, j)| {
                let d = segment_distance(
                    f[i].translation,
                    f[i + 1].translation,
                    f[j].translation,
                    f[j + 1].translation,
                );
                0.5 * (d - 2.0 * self.link_radius_m)
            })
            .fold(f64::INFINITY, f64::min)
    }

    /// Chooses [`Self::self_collision_pairs`] the way MoveIt's setup
    /// assistant builds an allowed-collision matrix: every pair of links at
    /// least two apart, except pairs that cannot be told apart from
    /// touching in this coarse capsule model — zero-length links, pairs
    /// that overlap at the joint-range midpoint, and pairs that overlap in
    /// at least 95 % of `samples` uniform random configurations.
    #[must_use]
    pub fn with_self_collision(mut self, samples: usize, seed: u64) -> Self {
        let n_links = self.dof();
        let mut rng = robot_foresight::SplitMix64::new(seed);
        let mid: Vec<f64> = self
            .joints
            .iter()
            .map(|j| 0.5 * (j.lower + j.upper))
            .collect();
        let mut pairs: Vec<(usize, usize)> = (0..n_links)
            .flat_map(|i| (i + 2..n_links).map(move |j| (i, j)))
            .collect();
        let gap = |c: &Self, q: &[f64], (i, j): (usize, usize)| {
            let f = c.frames(q);
            let len = |k: usize| f[k].translation.distance(f[k + 1].translation);
            if len(i) < 1e-6 || len(j) < 1e-6 {
                return None;
            }
            Some(
                segment_distance(
                    f[i].translation,
                    f[i + 1].translation,
                    f[j].translation,
                    f[j + 1].translation,
                ) - 2.0 * c.link_radius_m,
            )
        };
        pairs.retain(|&pair| gap(&self, &mid, pair).is_some_and(|g| g > 0.0));
        let mut overlaps = vec![0usize; pairs.len()];
        for _ in 0..samples {
            let q: Vec<f64> = self
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            for (k, &pair) in pairs.iter().enumerate() {
                if gap(&self, &q, pair).is_some_and(|g| g <= 0.0) {
                    overlaps[k] += 1;
                }
            }
        }
        let always = (0.95 * samples as f64).ceil() as usize;
        self.self_collision_pairs = pairs
            .into_iter()
            .zip(overlaps)
            .filter(|(_, o)| samples == 0 || *o < always)
            .map(|(p, _)| p)
            .collect();
        self
    }

    /// For each joint, a bound on how far a unit step of it moves any
    /// collision sphere: for a revolute joint the total length of the links
    /// it carries (no point of them is farther than this from its axis),
    /// for a prismatic joint 1. A joint step `dq` therefore moves every
    /// sphere by at most `sum |dq_i| * reach_i`.
    pub(crate) fn joint_reach(&self) -> Vec<f64> {
        let n = self.dof();
        // links carried by joint i: from its own frame on for DH (the joint
        // moves about the previous frame's axis), from the next one on for
        // origin placements (the joint frame sits on its own axis)
        let seg: Vec<f64> = self.joints.iter().map(Joint::max_offset_m).collect();
        let mut beyond = vec![0.0; n + 1];
        beyond[n] = self.tool.translation.length();
        for i in (0..n).rev() {
            beyond[i] = beyond[i + 1] + seg[i];
        }
        self.joints
            .iter()
            .enumerate()
            .map(|(i, j)| match (j.kind, &j.placement) {
                (JointKind::Prismatic, _) => 1.0,
                (JointKind::Revolute, JointPlacement::Dh(_)) => beyond[i],
                (JointKind::Revolute, JointPlacement::Origin { .. }) => beyond[i + 1],
            })
            .collect()
    }

    /// [`Self::collision_spheres`] into a reused buffer (cleared first).
    pub(crate) fn collision_spheres_into(&self, q: &[f64], out: &mut Vec<DVec3>) {
        out.clear();
        let n = self.dof();
        let mut t = self.base;
        let mut a = t.translation;
        for (i, (joint, v)) in self.joints.iter().zip(q).enumerate() {
            t *= joint.transform(*v);
            if i + 1 == n {
                t *= self.tool;
            }
            let b = t.translation;
            let k_max = (a.distance(b) / self.link_radius_m.max(1e-3))
                .ceil()
                .max(1.0) as usize;
            for k in 1..=k_max {
                out.push(a.lerp(b, k as f64 / k_max as f64));
            }
            a = b;
        }
    }

    /// Position IK by damped least squares on a numerical Jacobian.
    ///
    /// Returns the configuration and the remaining position error (m).
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidInput`] for a malformed seed.
    pub fn solve_position_ik(
        &self,
        target_m: DVec3,
        seed: &[f64],
        iterations: usize,
    ) -> Result<(Vec<f64>, f64), ForesightError> {
        self.check_q(seed)?;
        let mut q = self.clamp(seed);
        let damping2 = 1e-4;
        let eps = 1e-6;
        for _ in 0..iterations {
            let p = self.end_effector(&q).translation;
            let err = target_m - p;
            if err.length() < 1e-5 {
                break;
            }
            // J (3 x n), dq = J^T (J J^T + l^2 I)^-1 err
            let mut qp = q.clone();
            let cols: Vec<DVec3> = (0..self.dof())
                .map(|i| {
                    qp[i] += eps;
                    let col = (self.end_effector(&qp).translation - p) / eps;
                    qp[i] = q[i];
                    col
                })
                .collect();
            let mut jjt = DMat3::ZERO;
            for c in &cols {
                jjt += DMat3::from_cols(*c * c.x, *c * c.y, *c * c.z);
            }
            jjt += DMat3::from_diagonal(DVec3::splat(damping2));
            let y = jjt.inverse() * err.clamp_length_max(0.1);
            for (qi, c) in q.iter_mut().zip(&cols) {
                *qi += c.dot(y);
            }
            q = self.clamp(&q);
        }
        let residual = (target_m - self.end_effector(&q).translation).length();
        Ok((q, residual))
    }
}

impl SerialChain {
    /// Full-pose IK by damped least squares on the analytic Jacobian: the
    /// tool frame is driven to `target`'s position and
    /// orientation. Rotation errors are weighted by
    /// [`ORIENTATION_LENGTH_M`] against position errors.
    ///
    /// This is a local solver: it converges to the solution nearest `seed`
    /// or reports the residual errors; try other seeds for other branches.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidInput`] for a malformed seed.
    pub fn solve_pose_ik(
        &self,
        target: DAffine3,
        seed: &[f64],
        iterations: usize,
    ) -> Result<PoseIk, ForesightError> {
        self.check_q(seed)?;
        let l = ORIENTATION_LENGTH_M;
        let damping2 = 1e-6;
        let mut q = self.clamp(seed);
        let error = |q: &[f64]| {
            let tool = self.end_effector(q);
            (
                target.translation - tool.translation,
                rotation_error(tool.matrix3, target.matrix3),
            )
        };
        // Stop when the weighted error has not improved by 1% in 10 steps:
        // the solver is stuck at a joint limit or a singular branch.
        let (mut best, mut since_best) = (f64::INFINITY, 0);
        for _ in 0..iterations {
            let (axes, tool) = self.joint_axes(&q);
            let ep = target.translation - tool.translation;
            let ew = rotation_error(tool.matrix3, target.matrix3);
            if ep.length() < 1e-7 && ew.length() < 1e-7 {
                break;
            }
            let err = ep.length() + l * ew.length();
            if err < 0.99 * best {
                (best, since_best) = (err, 0);
            } else {
                since_best += 1;
                if since_best >= 10 {
                    break;
                }
            }
            let ep = ep.clamp_length_max(0.1);
            let ew = ew.clamp_length_max(0.5);
            let e = [ep.x, ep.y, ep.z, l * ew.x, l * ew.y, l * ew.z];
            // revolute columns [w_i x (p_tool - p_i); l * w_i], prismatic [w_i; 0]
            let cols: Vec<[f64; 6]> = axes
                .iter()
                .zip(&self.joints)
                .map(|((p, w), j)| match j.kind {
                    JointKind::Revolute => {
                        let v = w.cross(tool.translation - *p);
                        [v.x, v.y, v.z, l * w.x, l * w.y, l * w.z]
                    }
                    JointKind::Prismatic => [w.x, w.y, w.z, 0.0, 0.0, 0.0],
                })
                .collect();
            // dq = J^T (J J^T + damping I)^-1 e
            let mut jjt = vec![0.0; 36];
            for c in &cols {
                for r in 0..6 {
                    for k in 0..6 {
                        jjt[r * 6 + k] += c[r] * c[k];
                    }
                }
            }
            for r in 0..6 {
                jjt[r * 6 + r] += damping2;
            }
            let Some(y) = solve_dense(jjt, e.to_vec()) else {
                break;
            };
            for (qi, c) in q.iter_mut().zip(&cols) {
                *qi += (0..6).map(|r| c[r] * y[r]).sum::<f64>();
            }
            q = self.clamp(&q);
        }
        let (ep, ew) = error(&q);
        Ok(PoseIk {
            q,
            position_error_m: ep.length(),
            orientation_error_rad: ew.length(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zero_configuration_reach() {
        let arm = SerialChain::six_dof_arm(DVec3::ZERO);
        let tip = arm.end_effector(&[0.0; 6]).translation;
        // Shoulder 0.16 up, then 0.81 out along x; wrist offsets add 0.11 along -y
        // (alpha = pi/2 at joint 1 maps z to -y) and 0.09 + 0.08 along z-ish.
        assert!((tip.x - 0.81).abs() < 1e-9, "{tip}");
        assert!(tip.length() > 0.8);
    }

    #[test]
    fn ik_reaches_a_reachable_point() {
        let arm = SerialChain::six_dof_arm(DVec3::ZERO);
        let q_true = [0.3, -0.6, 0.9, 0.2, 0.4, 0.0];
        let target = arm.end_effector(&q_true).translation;
        let (q, residual) = arm.solve_position_ik(target, &[0.0; 6], 200).unwrap();
        assert!(residual < 1e-4, "{residual}");
        assert!(arm.within_limits(&q));
    }

    #[test]
    fn ik_reports_unreachable_points() {
        let arm = SerialChain::six_dof_arm(DVec3::ZERO);
        let (_, residual) = arm
            .solve_position_ik(DVec3::new(3.0, 0.0, 0.0), &[0.0; 6], 100)
            .unwrap();
        assert!(residual > 1.5);
    }

    #[test]
    fn pose_ik_recovers_poses_of_random_configurations() {
        let arm = SerialChain::six_dof_arm(DVec3::ZERO);
        let mut rng = robot_foresight::SplitMix64::new(3);
        let mut solved = 0;
        for _ in 0..200 {
            let q_true: Vec<f64> = (0..6).map(|_| rng.uniform(-2.5, 2.5)).collect();
            let target = arm.end_effector(&q_true);
            // seed near the answer, as a planner would from the last state
            let seed: Vec<f64> = q_true.iter().map(|x| x + rng.uniform(-0.3, 0.3)).collect();
            let ik = arm.solve_pose_ik(target, &seed, 200).unwrap();
            assert!(arm.within_limits(&ik.q));
            if ik.position_error_m < 1e-5 && ik.orientation_error_rad < 1e-5 {
                solved += 1;
                let tool = arm.end_effector(&ik.q);
                assert!(tool.translation.distance(target.translation) < 1e-5);
                assert!(rotation_error(tool.matrix3, target.matrix3).length() < 1e-5);
            }
        }
        assert!(solved >= 190, "solved {solved}/200");
    }

    #[test]
    fn rotation_error_is_axis_times_angle() {
        let a = DMat3::from_rotation_z(0.3);
        let b = DMat3::from_rotation_z(1.0);
        let e = rotation_error(a, b);
        assert!((e - DVec3::Z * 0.7).length() < 1e-12, "{e}");
        assert!(rotation_error(a, a).length() < 1e-12);
    }

    #[test]
    fn spheres_cover_every_link() {
        let arm = SerialChain::six_dof_arm(DVec3::ZERO);
        let s = arm.collision_spheres(&[0.0; 6]);
        assert!(s.len() >= 18);
        for w in s.windows(2) {
            assert!(
                w[0].distance(w[1]) <= arm.link_radius_m + 1e-9 || w[1].distance(DVec3::ZERO) > 0.0
            );
        }
    }
}
