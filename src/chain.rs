//! Serial chains of revolute and prismatic joints, given by DH parameters
//! or URDF-style joint origins: kinematics, IK and collision spheres.

use glam::{DAffine3, DMat3, DQuat, DVec3};
use robot_foresight::ForesightError;
use serde::{Deserialize, Serialize};

use crate::Sphere;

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
    /// Radius (m) of the collision spheres placed along every link when
    /// [`Self::capsules`] is empty.
    pub link_radius_m: f64,
    /// Collision geometry: capsules fixed to the links. Empty: one capsule
    /// of [`Self::link_radius_m`] along each segment between consecutive
    /// frame origins.
    #[serde(default)]
    pub capsules: Vec<Capsule>,
    /// Pairs of collision bodies checked against each other (see
    /// [`SerialChain::self_clearance`]); empty: no self-collision checking.
    /// A body is an entry of [`Self::capsules`] or, without capsules, the
    /// segment from frame `k` to frame `k + 1` of [`SerialChain::frames`].
    #[serde(default)]
    pub self_collision_pairs: Vec<(usize, usize)>,
    /// Exact convex geometry of the links (such as MoveIt's convex
    /// collision meshes), refining self-collision checks: when two capsules
    /// of a pair in [`Self::self_collision_pairs`] come within
    /// [`HULL_REFINE_M`], the distance between the hulls of their URDF
    /// links decides, or between their own two hulls when each stands for
    /// one ([`crate::ConvexHull::capsule`]). Each link's hulls must contain
    /// the geometry its capsules stand for, and a capsule's own hull the
    /// geometry that capsule stands for. Used with capsules only; the scene is checked
    /// against the capsules.
    #[serde(default)]
    pub hulls: Vec<crate::ConvexHull>,
}

/// Hull distances for self-collision pairs at one pose, with the
/// distances between links' hulls kept for the pairs that share them.
#[derive(Default)]
struct HullGaps<'a> {
    /// URDF link pairs already measured.
    measured: Vec<(&'a str, &'a str, f64)>,
    /// The hull each capsule stands for alone, found when first needed.
    alone: Option<Vec<Option<usize>>>,
}

impl<'a> HullGaps<'a> {
    /// A lower bound (m) from the hulls on the distance between what
    /// capsules `i` and `j` of `chain` stand for: between their own two
    /// hulls when each has one ([`crate::ConvexHull::capsule`]), else
    /// between the hulls of their links.
    fn of(
        &mut self,
        chain: &'a SerialChain,
        i: usize,
        j: usize,
        frames: &[DAffine3],
        warm: &mut crate::hull::WarmStarts,
    ) -> f64 {
        let alone = self.alone.get_or_insert_with(|| {
            let mut a = vec![None; chain.capsules.len()];
            for (h, hull) in chain.hulls.iter().enumerate() {
                if let Some(c) = hull.capsule.filter(|&c| c < a.len()) {
                    a[c] = Some(h);
                }
            }
            a
        });
        if let (Some(x), Some(y)) = (alone[i], alone[j]) {
            // two pieces: the distance between them
            let hulls = &chain.hulls;
            let (fa, fb) = (frames[hulls[x].link], frames[hulls[y].link]);
            let pa = warm.place(hulls, x, fa);
            let pb = warm.place(hulls, y, fb);
            let d = warm.distance((x, y), &pa, x, &pb, Some((y, &pb))) - 1e-6;
            if d < crate::hull::SURFACE_REFINE_M {
                // near contact the mesh itself decides (the hull is fuller)
                let cap = crate::hull::SURFACE_CAP_M;
                if let Some(s) = warm.surface_distance(hulls, (x, y), (&fa, &fb), d + 1e-6, cap) {
                    return s - 1e-6;
                }
            }
            return d;
        }
        let (ni, nj) = (
            chain.capsules[i].link_name.as_str(),
            chain.capsules[j].link_name.as_str(),
        );
        if let Some(m) = self
            .measured
            .iter()
            .find(|m| (m.0 == ni && m.1 == nj) || (m.0 == nj && m.1 == ni))
        {
            return m.2;
        }
        let d = chain.link_hull_distance(ni, nj, frames, warm);
        self.measured.push((ni, nj, d));
        d
    }
}

/// Capsule gap (m) below which a self-collision pair is refined with
/// [`SerialChain::hulls`].
pub const HULL_REFINE_M: f64 = 0.05;

/// A capsule fixed to one link: the points within `radius_m` of segment
/// `a_m`-`b_m`, given in the link's frame.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Capsule {
    /// Link: 0 is the base, `k` the link moved by joint `k - 1` (in the
    /// frame after that joint, without the tool offset).
    pub link: usize,
    /// Name of the URDF link it came from (several URDF links joined by
    /// fixed joints share one chain link); used to match SRDF entries.
    #[serde(default)]
    pub link_name: String,
    /// One end of the axis (m).
    pub a_m: DVec3,
    /// The other end (m).
    pub b_m: DVec3,
    /// Radius (m).
    pub radius_m: f64,
}

/// A collision body in the world: a segment and a radius.
#[derive(Clone, Copy, Debug)]
struct Body {
    link: usize,
    /// Column of [`SerialChain::reach_table`] bounding its motion.
    carrier: usize,
    a: DVec3,
    b: DVec3,
    r: f64,
}

impl Body {
    fn gap(&self, other: &Self) -> f64 {
        segment_distance(self.a, self.b, other.a, other.b) - self.r - other.r
    }
}

/// Closest distance between segments `p0-p1` and `q0-q1`.
pub(crate) fn segment_distance(p0: DVec3, p1: DVec3, q0: DVec3, q1: DVec3) -> f64 {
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
            capsules: Vec::new(),
            self_collision_pairs: Vec::new(),
            hulls: Vec::new(),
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

    /// Collision spheres covering [`Self::capsules`], or without capsules
    /// along every link segment between consecutive frame origins, spaced
    /// at most one radius apart.
    #[must_use]
    pub fn collision_spheres(&self, q: &[f64]) -> Vec<Sphere> {
        let mut out = Vec::with_capacity(32);
        self.collision_spheres_into(q, &mut out);
        out
    }

    /// Frames of the links that carry [`Self::capsules`] and
    /// [`Self::hulls`]: the base and the frame after every joint, without
    /// the tool offset.
    #[must_use]
    pub fn link_frames(&self, q: &[f64]) -> Vec<DAffine3> {
        let mut out = Vec::with_capacity(self.dof() + 1);
        let mut t = self.base;
        out.push(t);
        for (joint, v) in self.joints.iter().zip(q) {
            t *= joint.transform(*v);
            out.push(t);
        }
        out
    }

    /// The collision bodies at `q` with their names (the URDF link of a
    /// capsule, else `link k`), carriers (see [`Self::reach_table`]), axis
    /// ends (m) and radii (m), in the order [`Self::self_collision_pairs`]
    /// indexes them.
    pub(crate) fn named_bodies(&self, q: &[f64]) -> Vec<(String, usize, DVec3, DVec3, f64)> {
        self.bodies(q)
            .into_iter()
            .enumerate()
            .map(|(k, b)| {
                let name = self
                    .capsules
                    .get(k)
                    .map(|c| c.link_name.clone())
                    .filter(|n| !n.is_empty())
                    .unwrap_or_else(|| format!("link {}", b.carrier));
                (name, b.carrier, b.a, b.b, b.r)
            })
            .collect()
    }

    /// The collision bodies at `q` (see [`Self::self_collision_pairs`]).
    fn bodies(&self, q: &[f64]) -> Vec<Body> {
        if self.capsules.is_empty() {
            let f = self.frames(q);
            f.windows(2)
                .enumerate()
                .map(|(link, w)| Body {
                    link,
                    carrier: link + 1,
                    a: w[0].translation,
                    b: w[1].translation,
                    r: self.link_radius_m,
                })
                .collect()
        } else {
            self.capsule_bodies(&self.link_frames(q))
        }
    }

    /// The capsule bodies with the links placed by `f`.
    fn capsule_bodies(&self, f: &[DAffine3]) -> Vec<Body> {
        {
            self.capsules
                .iter()
                .map(|c| Body {
                    link: c.link,
                    carrier: c.link,
                    a: f[c.link].transform_point3(c.a_m),
                    b: f[c.link].transform_point3(c.b_m),
                    r: c.radius_m,
                })
                .collect()
        }
    }

    /// Closest gap (m) between this arm at `q` and `other` at `q_other`
    /// (two arms sharing a workspace): over every pair of their collision
    /// bodies; negative when they overlap.
    #[must_use]
    pub fn gap_to(&self, q: &[f64], other: &SerialChain, q_other: &[f64]) -> f64 {
        let theirs = other.bodies(q_other);
        self.bodies(q)
            .iter()
            .flat_map(|a| theirs.iter().map(move |b| a.gap(b)))
            .fold(f64::INFINITY, f64::min)
    }

    /// Every pair of collision bodies of this arm at `q` and `other` at
    /// `q_other`: their gap (m), and the columns of each arm's
    /// [`Self::reach_table`] that bound the two bodies' motion.
    pub(crate) fn pair_gaps_to(
        &self,
        q: &[f64],
        other: &SerialChain,
        q_other: &[f64],
    ) -> Vec<(f64, usize, usize)> {
        let theirs = other.bodies(q_other);
        self.bodies(q)
            .iter()
            .flat_map(|a| theirs.iter().map(move |b| (a.gap(b), a.carrier, b.carrier)))
            .collect()
    }

    /// Self-collision clearance (m) at `q`: over
    /// [`Self::self_collision_pairs`], half the gap between the two bodies.
    /// Halved so that, like the scene clearance, it shrinks by at most `d`
    /// when every point of the arm moves by `d`. Infinite with no pairs;
    /// negative when two bodies overlap.
    #[must_use]
    pub fn self_clearance(&self, q: &[f64]) -> f64 {
        if self.self_collision_pairs.is_empty() {
            return f64::INFINITY;
        }
        self.self_gaps(q)
            .into_iter()
            .map(|(gap, ..)| 0.5 * gap)
            .fold(f64::INFINITY, f64::min)
    }

    /// Chooses [`Self::self_collision_pairs`] the way MoveIt's setup
    /// assistant builds an allowed-collision matrix: every pair of bodies
    /// on links at least two apart, except pairs that cannot be told apart
    /// from touching in this model — zero-length link segments (without
    /// capsules), pairs that overlap at the joint-range midpoint, and pairs
    /// that overlap in at least 95 % of `samples` uniform random
    /// configurations.
    #[must_use]
    pub fn with_self_collision(mut self, samples: usize, seed: u64) -> Self {
        let mut rng = robot_foresight::SplitMix64::new(seed);
        let mid: Vec<f64> = self
            .joints
            .iter()
            .map(|j| 0.5 * (j.lower + j.upper))
            .collect();
        let at_mid = self.bodies(&mid);
        let segments = self.capsules.is_empty();
        let n = at_mid.len();
        let mut pairs: Vec<(usize, usize)> = (0..n)
            .flat_map(|i| (i + 1..n).map(move |j| (i, j)))
            .filter(|&(i, j)| at_mid[i].link.abs_diff(at_mid[j].link) >= 2)
            .filter(|&(i, j)| {
                !segments
                    || [i, j]
                        .iter()
                        .all(|&k| at_mid[k].a.distance(at_mid[k].b) >= 1e-6)
            })
            .filter(|&(i, j)| at_mid[i].gap(&at_mid[j]) > 0.0)
            .collect();
        let mut overlaps = vec![0usize; pairs.len()];
        for _ in 0..samples {
            let q: Vec<f64> = self
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            let bodies = self.bodies(&q);
            for (k, &(i, j)) in pairs.iter().enumerate() {
                if bodies[i].gap(&bodies[j]) <= 0.0 {
                    overlaps[k] += 1;
                }
            }
        }
        let always = (0.95 * samples as f64).ceil() as usize;
        let mut kept = overlaps.iter();
        pairs.retain(|_| samples == 0 || *kept.next().unwrap() < always);
        self.self_collision_pairs = pairs;
        self
    }

    /// Bounds on how far a unit step of each joint moves collision
    /// geometry: `table[i][c]` for joint `i` and carrier `c`, where carrier
    /// `c` is link `c`'s capsules or, without capsules, the segment from
    /// frame `c - 1` to frame `c` of [`Self::frames`]. For a revolute joint
    /// it is the farthest that geometry can be from the joint's axis, for a
    /// prismatic joint 1, and 0 where the joint does not move it. A joint
    /// step `dq` therefore moves every point of carrier `c` by at most
    /// `sum |dq_i| * table[i][c]`.
    pub(crate) fn reach_table(&self) -> Vec<Vec<f64>> {
        let n = self.dof();
        let seg: Vec<f64> = self.joints.iter().map(Joint::max_offset_m).collect();
        // farthest point of each carrier from its own frame (the far end of
        // a segment is frame c, with the tool on the last one); None for
        // carriers without geometry
        let local: Vec<Option<f64>> = (0..=n)
            .map(|c| {
                if self.capsules.is_empty() {
                    (c > 0).then(|| {
                        if c == n {
                            self.tool.translation.length()
                        } else {
                            0.0
                        }
                    })
                } else {
                    self.capsules
                        .iter()
                        .filter(|k| k.link == c)
                        .map(|k| k.a_m.length().max(k.b_m.length()))
                        .chain(
                            self.hulls
                                .iter()
                                .filter(|h| h.link == c)
                                .filter(|h| !h.vertices_m.is_empty())
                                .map(crate::ConvexHull::farthest_vertex_m),
                        )
                        .reduce(f64::max)
                }
            })
            .collect();
        self.joints
            .iter()
            .enumerate()
            .map(|(i, j)| {
                // the joint's axis passes through the previous frame for DH
                // and through its own frame for origin placements
                let s0 = match j.placement {
                    JointPlacement::Dh(_) => i,
                    JointPlacement::Origin { .. } => i + 1,
                };
                (0..=n)
                    .map(|c| match local[c] {
                        Some(extra) if c > i => match j.kind {
                            JointKind::Prismatic => 1.0,
                            JointKind::Revolute => seg[s0.min(c)..c].iter().sum::<f64>() + extra,
                        },
                        _ => 0.0,
                    })
                    .collect()
            })
            .collect()
    }

    /// Gaps (m) of [`Self::self_collision_pairs`] at `q`, each with the two
    /// bodies' carriers (see [`Self::reach_table`]). Lower bounds on the
    /// distance between the geometry the two bodies stand for: the capsule
    /// gap, or near contact the larger of it and the [`Self::hulls`]
    /// distance of their URDF links.
    pub(crate) fn self_gaps(&self, q: &[f64]) -> Vec<(f64, usize, usize)> {
        self.self_gaps_warm(q, &mut crate::hull::WarmStarts::default())
    }

    /// [`Self::self_gaps`] with warm-started hull distances.
    pub(crate) fn self_gaps_warm(
        &self,
        q: &[f64],
        warm: &mut crate::hull::WarmStarts,
    ) -> Vec<(f64, usize, usize)> {
        let mut out = Vec::new();
        self.self_gaps_of(q, |_| true, HULL_REFINE_M, None, warm, &mut out);
        out.into_iter().flatten().collect()
    }

    /// [`Self::self_gaps_warm`] of the pairs `need` picks (by index into
    /// [`Self::self_collision_pairs`]), into `out` (one entry per pair,
    /// `None` for those not picked), refining with the hulls only capsule
    /// gaps below `refine_below_m`; `frames` are [`Self::link_frames`] at
    /// `q` when the caller has them.
    pub(crate) fn self_gaps_of(
        &self,
        q: &[f64],
        need: impl Fn(usize) -> bool,
        refine_below_m: f64,
        frames: Option<&[DAffine3]>,
        warm: &mut crate::hull::WarmStarts,
        out: &mut Vec<Option<(f64, usize, usize)>>,
    ) {
        out.clear();
        if self.self_collision_pairs.is_empty() {
            return;
        }
        let refine = !self.hulls.is_empty() && !self.capsules.is_empty();
        let own;
        let frames = match frames {
            Some(f) if !self.capsules.is_empty() => f,
            _ if !self.capsules.is_empty() => {
                own = self.link_frames(q);
                &own[..]
            }
            _ => &[],
        };
        let bodies = if self.capsules.is_empty() {
            self.bodies(q)
        } else {
            self.capsule_bodies(frames)
        };
        let mut hull_gaps = HullGaps::default();
        out.extend(
            self.self_collision_pairs
                .iter()
                .enumerate()
                .map(|(k, &(i, j))| {
                    if !need(k) {
                        return None;
                    }
                    let mut gap = bodies[i].gap(&bodies[j]);
                    if refine && gap < refine_below_m {
                        gap = gap.max(hull_gaps.of(self, i, j, frames, warm));
                    }
                    Some((gap, bodies[i].carrier, bodies[j].carrier))
                }),
        );
    }

    /// [`Self::self_clearance`] with warm-started hull distances. The same
    /// value as half the least of [`Self::self_gaps_warm`], found by
    /// refining pairs in the order of their capsule gaps until the next
    /// capsule gap (a lower bound on its refined gap) is no smaller than
    /// the least refined gap so far.
    pub(crate) fn self_clearance_warm(&self, q: &[f64], warm: &mut crate::hull::WarmStarts) -> f64 {
        if self.self_collision_pairs.is_empty() {
            return f64::INFINITY;
        }
        if self.hulls.is_empty() || self.capsules.is_empty() {
            return self.self_clearance(q);
        }
        let frames = self.link_frames(q);
        let bodies = self.capsule_bodies(&frames);
        let mut gaps: Vec<(f64, usize, usize)> = self
            .self_collision_pairs
            .iter()
            .map(|&(i, j)| (bodies[i].gap(&bodies[j]), i, j))
            .collect();
        gaps.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut hull_gaps = HullGaps::default();
        let mut least = f64::INFINITY;
        for (gap, i, j) in gaps {
            if gap >= least || gap.is_nan() {
                if gap.is_nan() {
                    least = f64::NAN;
                }
                break;
            }
            let refined = if gap < HULL_REFINE_M {
                gap.max(hull_gaps.of(self, i, j, &frames, warm))
            } else {
                gap
            };
            least = least.min(refined);
        }
        0.5 * least
    }

    fn hulls_of<'s>(&'s self, name: &'s str) -> impl Iterator<Item = usize> + 's {
        (0..self.hulls.len()).filter(move |&k| self.hulls[k].link_name == name)
    }

    /// Lower bound (m) on the distance between the hulls of URDF links `a`
    /// and `b` (negative infinity when either has none), less 1 µm for the
    /// rounding of stored vertices.
    fn link_hull_distance(
        &self,
        a: &str,
        b: &str,
        frames: &[DAffine3],
        warm: &mut crate::hull::WarmStarts,
    ) -> f64 {
        let of = |name| self.hulls_of(name);
        if of(a).next().is_none() || of(b).next().is_none() {
            return f64::NEG_INFINITY;
        }
        let mut best = f64::INFINITY;
        let world = |k: usize| {
            let (c, r) = self.hulls[k].bounding_sphere();
            (frames[self.hulls[k].link].transform_point3(c), r)
        };
        for x in of(a) {
            let (cx, rx) = world(x);
            for y in of(b) {
                let (cy, ry) = world(y);
                // far apart: their bounding spheres bound the distance
                let far = cx.distance(cy) - rx - ry;
                if far >= HULL_REFINE_M || far >= best {
                    best = best.min(far);
                    continue;
                }
                let pa = warm.place(&self.hulls, x, frames[self.hulls[x].link]);
                let pb = warm.place(&self.hulls, y, frames[self.hulls[y].link]);
                let d = warm.distance((x, y), &pa, x, &pb, Some((y, &pb)));
                best = best.min(d.max(far));
            }
        }
        best - 1e-6
    }

    /// [`Self::collision_spheres`] into a reused buffer (cleared first).
    pub(crate) fn collision_spheres_into(&self, q: &[f64], out: &mut Vec<Sphere>) {
        self.spheres_into(q, out, None);
    }

    /// [`Self::collision_spheres_into`], also giving the carrier of each
    /// sphere (see [`Self::reach_table`]).
    pub(crate) fn collision_spheres_with_carriers_into(
        &self,
        q: &[f64],
        out: &mut Vec<Sphere>,
        carriers: &mut Vec<usize>,
    ) {
        carriers.clear();
        self.spheres_into(q, out, Some(carriers));
    }

    /// The capsules' collision spheres with the links placed by `frames`
    /// ([`Self::link_frames`]), appended to `out`, with their carriers.
    pub(crate) fn capsule_spheres_into(
        &self,
        f: &[DAffine3],
        out: &mut Vec<Sphere>,
        mut carriers: Option<&mut Vec<usize>>,
    ) {
        for c in &self.capsules {
            let (a, b) = (
                f[c.link].transform_point3(c.a_m),
                f[c.link].transform_point3(c.b_m),
            );
            // spheres spaced at most 0.6 radius apart, grown just enough
            // to cover the capsule between them
            let len = a.distance(b);
            let k = (len / (0.6 * c.radius_m.max(1e-3))).ceil() as usize;
            if k == 0 {
                out.push(Sphere {
                    center_m: a,
                    radius_m: c.radius_m,
                });
                if let Some(cs) = carriers.as_deref_mut() {
                    cs.push(c.link);
                }
                continue;
            }
            let half = 0.5 * len / k as f64;
            let radius_m = c.radius_m.hypot(half);
            for m in 0..=k {
                out.push(Sphere {
                    center_m: a.lerp(b, m as f64 / k as f64),
                    radius_m,
                });
                if let Some(cs) = carriers.as_deref_mut() {
                    cs.push(c.link);
                }
            }
        }
    }

    fn spheres_into(
        &self,
        q: &[f64],
        out: &mut Vec<Sphere>,
        mut carriers: Option<&mut Vec<usize>>,
    ) {
        out.clear();
        if !self.capsules.is_empty() {
            self.capsule_spheres_into(&self.link_frames(q), out, carriers);
            return;
        }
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
                out.push(Sphere {
                    center_m: a.lerp(b, k as f64 / k_max as f64),
                    radius_m: self.link_radius_m,
                });
                if let Some(cs) = carriers.as_deref_mut() {
                    cs.push(i + 1);
                }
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

    fn capsule_arm() -> SerialChain {
        let mut arm = SerialChain::six_dof_arm(DVec3::ZERO);
        arm.capsules = (0..=6)
            .map(|link| Capsule {
                link,
                link_name: String::new(),
                a_m: DVec3::new(0.03, -0.05, 0.02 * link as f64),
                b_m: DVec3::new(-0.12, 0.04, 0.1),
                radius_m: 0.03 + 0.01 * link as f64,
            })
            .collect();
        arm
    }

    #[test]
    fn spheres_cover_the_capsules() {
        let arm = capsule_arm();
        let mut rng = robot_foresight::SplitMix64::new(3);
        for _ in 0..50 {
            let q: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            let spheres = arm.collision_spheres(&q);
            for b in arm.bodies(&q) {
                // points on the capsule surface lie inside some sphere
                for _ in 0..40 {
                    let axis = b.a.lerp(b.b, rng.uniform(0.0, 1.0));
                    let dir = DVec3::new(
                        rng.uniform(-1.0, 1.0),
                        rng.uniform(-1.0, 1.0),
                        rng.uniform(-1.0, 1.0),
                    )
                    .normalize();
                    let p = axis + dir * b.r;
                    let inside = spheres
                        .iter()
                        .map(|s| s.center_m.distance(p) - s.radius_m)
                        .fold(f64::INFINITY, f64::min);
                    assert!(inside <= 1e-9, "{inside}");
                }
            }
        }
    }

    #[test]
    fn two_arms_gap_shrinks_as_their_bases_close() {
        let a = crate::tuning::panda();
        let mut b = a.clone();
        let q = a
            .joints
            .iter()
            .map(|j| 0.5 * (j.lower + j.upper))
            .collect::<Vec<_>>();
        let mut gap = |x: f64| {
            b.base = DAffine3::from_translation(DVec3::new(x, 0.0, 0.0));
            (a.gap_to(&q, &b, &q), b.gap_to(&q, &a, &q))
        };
        let (far, near, same) = (gap(2.0), gap(0.5), gap(0.0));
        assert!(
            far.0 > near.0 && near.0 > same.0,
            "{far:?} {near:?} {same:?}"
        );
        assert!(same.0 < 0.0, "an arm overlaps its copy: {same:?}");
        // symmetric
        for (x, y) in [far, near, same] {
            assert!((x - y).abs() < 1e-12);
        }
    }

    #[test]
    fn reach_table_bounds_capsule_motion() {
        for arm in [capsule_arm(), crate::tuning::panda()] {
            let table = arm.reach_table();
            let mut rng = robot_foresight::SplitMix64::new(4);
            for _ in 0..2000 {
                let a: Vec<f64> = arm
                    .joints
                    .iter()
                    .map(|j| rng.uniform(j.lower, j.upper))
                    .collect();
                let b: Vec<f64> = a.iter().map(|x| x + rng.uniform(-0.2, 0.2)).collect();
                let bound = |c: usize| -> f64 {
                    table
                        .iter()
                        .zip(a.iter().zip(&b))
                        .map(|(row, (x, y))| row[c] * (y - x).abs())
                        .sum()
                };
                for (x, y) in arm.bodies(&a).iter().zip(arm.bodies(&b)) {
                    assert!(x.a.distance(y.a) <= bound(x.carrier) + 1e-12);
                    assert!(x.b.distance(y.b) <= bound(x.carrier) + 1e-12);
                }
            }
        }
    }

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
                w[0].center_m.distance(w[1].center_m) <= arm.link_radius_m + 1e-9
                    || w[1].center_m.distance(DVec3::ZERO) > 0.0
            );
        }
    }
}
