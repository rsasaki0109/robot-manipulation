//! The motion problem handed to every motion stage.

use std::sync::Arc;

use robot_foresight::{ForecastSet, ForesightError, WorldForecast};

use glam::{DAffine3, DVec3};

use crate::hull::{Points, WarmStarts};
use crate::{ManipScene, SerialChain, Sphere, HULL_REFINE_M};

/// When some sphere or pair is due to be measured again, every one due
/// within this many of the last step's length is measured with it: fewer,
/// longer steps than measuring each alone (about a third quicker than
/// measuring all of them at every step; 2 is slower, 5 the same).
const DUE_BATCH: f64 = 3.0;
/// Along a motion, capsules this close (m) to the scene or to each other
/// are measured again by their hulls. Farther, the capsule gap (a lower
/// bound) gives a step about as long and costs no hull distance: 1 cm is
/// a fifth quicker than [`HULL_REFINE_M`], and 5 mm no quicker.
const SEGMENT_REFINE_M: f64 = 0.01;

/// Plan a timed joint trajectory from `start_q` to `goal_q`.
#[derive(Clone, Debug)]
pub struct MotionProblem {
    /// The arm.
    pub chain: Arc<SerialChain>,
    /// Static obstacles.
    pub scene: Arc<ManipScene>,
    /// Predicted moving agents (hands, people, other robots).
    pub forecast: Arc<ForecastSet>,
    /// Start configuration (rad).
    pub start_q: Vec<f64>,
    /// Goal configuration (rad).
    pub goal_q: Vec<f64>,
    /// Start time (s).
    pub start_t_s: f64,
    /// Largest acceptable collision probability per link sphere at any instant.
    pub risk_threshold: f64,
    /// Longest trajectory considered (s).
    pub max_duration_s: f64,
}

impl MotionProblem {
    /// Validates sizes, limits and the forecast.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidInput`].
    pub fn validate(&self) -> Result<(), ForesightError> {
        self.chain.check_q(&self.start_q)?;
        self.chain.check_q(&self.goal_q)?;
        if !self.chain.within_limits(&self.start_q) || !self.chain.within_limits(&self.goal_q) {
            return Err(ForesightError::InvalidInput(
                "start or goal outside joint limits".into(),
            ));
        }
        if !(0.0..=1.0).contains(&self.risk_threshold)
            || self.max_duration_s.is_nan()
            || self.max_duration_s <= 0.0
            || !self.start_t_s.is_finite()
        {
            return Err(ForesightError::InvalidInput(
                "motion problem settings".into(),
            ));
        }
        self.forecast.validate()
    }

    /// Smallest static clearance (m) of the arm at `q`: to the scene, and
    /// to itself ([`SerialChain::self_clearance`]) when the chain has
    /// self-collision pairs.
    #[must_use]
    pub fn static_clearance(&self, q: &[f64]) -> f64 {
        if self.is_static_free() {
            return f64::INFINITY;
        }
        self.static_clearance_of(q, &self.chain.collision_spheres(q))
    }

    /// Whether the straight joint motion `a -> b` keeps more than
    /// `margin_m` of static clearance (scene and self) along all of it, not
    /// only at samples.
    ///
    /// Conservative advancement: along the motion no point of carrier `c`
    /// (a link's collision geometry) moves faster than
    /// `rate_c = sum |b_i - a_i| * reach[i][c]` per unit of the motion
    /// parameter (`SerialChain::reach_table`). A sphere `margin + s` clear of
    /// the scene therefore stays clear for the next `s / rate_c` of the
    /// motion. Joints before both carriers of a self-collision pair move
    /// it rigidly, so a pair with gap `2 margin + g` stays clear for the
    /// next `g / rate`, its `rate` summing only the joints `c1..c2` between
    /// its carriers (the higher carrier's speed in the lower one's frame).
    /// The check jumps by the smallest of these. Steps are at most `max_step_rad` of joint motion. Motions that
    /// pass within 0.01 mm of the margin count as blocked.
    #[must_use]
    pub fn segment_is_clear(&self, a: &[f64], b: &[f64], margin_m: f64, max_step_rad: f64) -> bool {
        self.segment_keeps_slack(a, b, margin_m, max_step_rad, 1e-5)
    }

    /// [`Self::segment_is_clear`], counting as blocked every motion that
    /// passes within `min_slack_m` of the margin. A larger `min_slack_m`
    /// rejects grazing motions after a few steps instead of advancing ever
    /// more slowly towards contact.
    pub(crate) fn segment_keeps_slack(
        &self,
        a: &[f64],
        b: &[f64],
        margin_m: f64,
        max_step_rad: f64,
        min_slack_m: f64,
    ) -> bool {
        if self.is_static_free() {
            return f64::INFINITY > margin_m;
        }
        let length = a
            .iter()
            .zip(b)
            .map(|(x, y)| (y - x) * (y - x))
            .sum::<f64>()
            .sqrt();
        let (rate, pair_rate) = motion_rates(&self.chain.reach_table(), a, b);
        let max_du = if length > 0.0 {
            (max_step_rad / length).max(1e-9)
        } else {
            1.0
        };
        let (mut q, mut spheres, mut on) =
            (a.to_vec(), Vec::with_capacity(64), Vec::with_capacity(64));
        let mut warm = WarmStarts::default();
        let mut gaps = Vec::new();
        // Each sphere (against the scene) and each self-collision pair
        // stays clear from where it was last measured until `until` (a
        // margin + s clear stays so for the next s / rate of the motion):
        // only those due are measured again. `check` measures the ones due
        // at u, or all of them without recording (`probe`), and is false
        // when one is too close.
        let capsules = !self.chain.capsules.is_empty();
        let mut until_s: Vec<f64> = Vec::new();
        let mut until_p: Vec<f64> = Vec::new();
        let mut check = |u: f64,
                         horizon: f64,
                         q: &mut Vec<f64>,
                         probe: bool,
                         until_s: &mut Vec<f64>,
                         until_p: &mut Vec<f64>|
         -> bool {
            for ((qi, x), y) in q.iter_mut().zip(a).zip(b) {
                *qi = x + (y - x) * u;
            }
            let due = |t: &Vec<f64>, k: usize| probe || t.get(k).is_none_or(|&t| t <= horizon);
            let pairs = self.chain.self_collision_pairs.len();
            if until_p.len() != pairs {
                until_p.clear();
                until_p.resize(pairs, f64::NEG_INFINITY);
            }
            let spheres_due = probe || until_s.is_empty() || until_s.iter().any(|&t| t <= u);
            let pairs_due = probe || until_p.iter().any(|&t| t <= u);
            // the links placed once for everything measured at u
            let frames =
                (capsules && (spheres_due || pairs_due)).then(|| self.chain.link_frames(q));
            if spheres_due {
                if let Some(f) = &frames {
                    spheres.clear();
                    on.clear();
                    self.chain
                        .capsule_spheres_into(f, &mut spheres, Some(&mut on));
                } else {
                    self.chain
                        .collision_spheres_with_carriers_into(q, &mut spheres, &mut on);
                }
                if until_s.len() != spheres.len() {
                    until_s.clear();
                    until_s.resize(spheres.len(), f64::NEG_INFINITY);
                }
                let mut hulls = HullClearance {
                    frames: frames.clone(),
                    links: Vec::new(),
                };
                for (k, (s, &c)) in spheres.iter().zip(&on).enumerate() {
                    if !due(until_s, k) {
                        continue;
                    }
                    let mut slack = self.scene.clearance(s.center_m, s.radius_m) - margin_m;
                    if slack < SEGMENT_REFINE_M && self.refines_with_hulls() {
                        slack = slack.max(hulls.of(self, q, c, &mut warm) - margin_m);
                    }
                    if slack.is_nan() || slack <= min_slack_m {
                        return false;
                    }
                    if !probe {
                        until_s[k] = u + slack / rate[c];
                    }
                }
            }
            if pairs_due {
                self.chain.self_gaps_of(
                    q,
                    |k| due(until_p, k),
                    SEGMENT_REFINE_M,
                    frames.as_deref(),
                    &mut warm,
                    &mut gaps,
                );
                for (k, g) in gaps.iter().enumerate() {
                    let Some((gap, c1, c2)) = *g else { continue };
                    let slack = gap - 2.0 * margin_m;
                    if slack.is_nan() || slack <= 2.0 * min_slack_m {
                        return false;
                    }
                    if !probe {
                        until_p[k] = u + slack / pair_rate[c1.min(c2)][c1.max(c2)];
                    }
                }
            }
            true
        };
        // A blocked motion is usually blocked in the middle: look there
        // first (any point that collides decides the answer).
        for u in [0.5, 0.25, 0.75] {
            if !check(u, u, &mut q, true, &mut until_s, &mut until_p) {
                return false;
            }
        }
        let (mut u, mut last) = (0.0, 0.0);
        loop {
            let horizon = u + DUE_BATCH * (u - last);
            if !check(u, horizon, &mut q, false, &mut until_s, &mut until_p) {
                return false;
            }
            if u >= 1.0 {
                return true;
            }
            let next = until_s
                .iter()
                .chain(&until_p)
                .fold(u + max_du, |m, &t| m.min(t));
            last = u;
            u = next.min(1.0);
        }
    }

    /// Nothing static to hit: no scene and no self-collision pairs.
    pub(crate) fn is_static_free(&self) -> bool {
        self.scene.spheres.is_empty()
            && self.scene.boxes.is_empty()
            && self.chain.self_collision_pairs.is_empty()
    }

    /// Largest per-sphere collision probability of the arm at `q`, `t_s`.
    #[must_use]
    pub fn risk(&self, q: &[f64], t_s: f64) -> f64 {
        if self.forecast.agents.is_empty() {
            return 0.0;
        }
        self.risk_of(&self.chain.collision_spheres(q), t_s)
    }

    /// Smallest clearance (m) of the arm to predicted agents at `t_s`.
    #[must_use]
    pub fn agent_clearance(&self, q: &[f64], t_s: f64) -> f64 {
        if self.forecast.agents.is_empty() {
            return f64::INFINITY;
        }
        self.agent_clearance_of(&self.chain.collision_spheres(q), t_s)
    }

    /// [`Self::static_clearance`] at `q` with its collision spheres
    /// precomputed.
    pub(crate) fn static_clearance_of(&self, q: &[f64], spheres: &[Sphere]) -> f64 {
        self.static_clearance_warm(q, spheres, &mut WarmStarts::default())
    }

    /// [`Self::static_clearance_of`] with warm-started hull distances, for
    /// a run of nearby poses (the samples along a trajectory).
    pub(crate) fn static_clearance_warm(
        &self,
        q: &[f64],
        spheres: &[Sphere],
        warm: &mut WarmStarts,
    ) -> f64 {
        let scene = spheres
            .iter()
            .map(|s| self.scene.clearance(s.center_m, s.radius_m))
            .fold(f64::INFINITY, f64::min);
        let scene = if scene < HULL_REFINE_M && self.refines_with_hulls() {
            // each sphere's clearance, or its link's hull clearance if larger
            let (mut spheres, mut on) = (Vec::new(), Vec::new());
            self.chain
                .collision_spheres_with_carriers_into(q, &mut spheres, &mut on);
            let mut hulls = HullClearance::default();
            spheres
                .iter()
                .zip(&on)
                .map(|(s, &c)| {
                    let clear = self.scene.clearance(s.center_m, s.radius_m);
                    if clear < HULL_REFINE_M {
                        clear.max(hulls.of(self, q, c, warm))
                    } else {
                        clear
                    }
                })
                .fold(f64::INFINITY, f64::min)
        } else {
            scene
        };
        scene.min(self.chain.self_clearance_warm(q, warm))
    }

    /// Whether [`SerialChain::hulls`] refine the capsules' checks.
    fn refines_with_hulls(&self) -> bool {
        !self.chain.hulls.is_empty() && !self.chain.capsules.is_empty()
    }

    /// A lower bound on the distance (m) from the [`SerialChain::hulls`] of
    /// carrier `link` (see `SerialChain::reach_table`) to the scene, with
    /// the links placed by `frames`: negative infinity for a link without
    /// hulls, zero on contact. Less 1 µm for the rounding of stored
    /// vertices. Obstacles beyond the hull's bounding sphere by
    /// [`HULL_REFINE_M`] are bounded through that sphere.
    fn link_scene_clearance(&self, frames: &[DAffine3], link: usize, warm: &mut WarmStarts) -> f64 {
        // warm-start keys of obstacles: past every hull index
        // (also on 32-bit targets such as wasm32)
        const OBSTACLE: usize = 1 << 24;
        let hulls = &self.chain.hulls;
        let corners = |b: &crate::Aabb| -> [DVec3; 8] {
            std::array::from_fn(|k| {
                DVec3::new(
                    if k & 1 == 0 { b.min_m.x } else { b.max_m.x },
                    if k & 2 == 0 { b.min_m.y } else { b.max_m.y },
                    if k & 4 == 0 { b.min_m.z } else { b.max_m.z },
                )
            })
        };
        // each hull of the link with its bounding sphere's distance to every
        // obstacle (a lower bound on the hull's): the nearest hulls first,
        // and none measured exactly that cannot come below the least found
        let first_sphere = self.scene.boxes.len();
        let mut near: Vec<(f64, usize, DVec3, f64)> = (0..hulls.len())
            .filter(|&k| hulls[k].link == link)
            .map(|k| {
                let (c, r) = hulls[k].bounding_sphere();
                let c = frames[link].transform_point3(c);
                let world_box = hulls[k].world_box(&frames[link]);
                let far = self
                    .scene
                    .boxes
                    .iter()
                    .map(|b| box_gap(b, c, r, world_box))
                    .chain(
                        self.scene
                            .spheres
                            .iter()
                            .map(|s| s.center_m.distance(c) - r - s.radius_m),
                    )
                    .fold(f64::INFINITY, f64::min);
                (far, k, c, r)
            })
            .collect();
        if near.is_empty() {
            return f64::NEG_INFINITY;
        }
        near.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut out = f64::INFINITY;
        for &(_, k, c, r) in &near {
            let placed = warm.place(hulls, k, frames[link]);
            let mut exact = |far: f64, obstacle: usize, target: &[DVec3], out: f64| {
                if far >= HULL_REFINE_M || far >= out {
                    // too far to matter, or no nearer than a hull already
                    // measured
                    return far;
                }
                warm.distance((k, OBSTACLE + obstacle), &placed, k, &Points(target), None)
                    .max(far)
            };
            let world_box = hulls[k].world_box(&frames[link]);
            for (i, b) in self.scene.boxes.iter().enumerate() {
                let d = exact(box_gap(b, c, r, world_box), i, &corners(b), out + 1e-6);
                out = out.min(d - 1e-6);
            }
            for (i, s) in self.scene.spheres.iter().enumerate() {
                let far = s.center_m.distance(c) - r - s.radius_m;
                let d = exact(
                    far + s.radius_m,
                    first_sphere + i,
                    &[s.center_m],
                    out + 1e-6 + s.radius_m,
                ) - s.radius_m;
                out = out.min(d - 1e-6);
            }
        }
        out
    }

    /// [`Self::risk`] of precomputed collision spheres.
    pub(crate) fn risk_of(&self, spheres: &[Sphere], t_s: f64) -> f64 {
        if self.forecast.agents.is_empty() {
            return 0.0;
        }
        spheres
            .iter()
            .map(|s| {
                self.forecast
                    .collision_probability(s.center_m, s.radius_m, t_s)
            })
            .fold(0.0, f64::max)
    }

    /// [`Self::agent_clearance`] of precomputed collision spheres.
    pub(crate) fn agent_clearance_of(&self, spheres: &[Sphere], t_s: f64) -> f64 {
        spheres
            .iter()
            .map(|s| self.forecast.clearance(s.center_m, s.radius_m, t_s))
            .fold(f64::INFINITY, f64::min)
    }

    /// Time (s) joint motion `from -> to` needs at the velocity limits.
    #[must_use]
    pub fn min_time_s(&self, from: &[f64], to: &[f64]) -> f64 {
        self.chain
            .joints
            .iter()
            .zip(from.iter().zip(to))
            .map(|(j, (a, b))| (b - a).abs() / j.max_velocity)
            .fold(0.0, f64::max)
    }
}

/// Bounds for the straight joint motion `a -> b` over a unit of its
/// parameter, from [`SerialChain::reach_table`]: how far any point of each
/// carrier moves, and for carriers `lo < hi` how far any point of `hi` moves
/// in the frame of `lo` (joints before both move them rigidly together).
pub(crate) fn motion_rates(table: &[Vec<f64>], a: &[f64], b: &[f64]) -> (Vec<f64>, Vec<Vec<f64>>) {
    let carriers = table.first().map_or(0, Vec::len);
    let sum = |c: usize, joints: std::ops::Range<usize>| {
        table[joints.clone()]
            .iter()
            .zip(&a[joints.clone()])
            .zip(&b[joints])
            .map(|((row, x), y)| row[c] * (y - x).abs())
            .sum::<f64>()
            * (1.0 + 1e-9)
            + 1e-12
    };
    let rate = (0..carriers).map(|c| sum(c, 0..table.len())).collect();
    let pair_rate = (0..carriers)
        .map(|lo| {
            (0..carriers)
                .map(|hi| sum(hi, lo.min(hi)..hi.min(table.len())))
                .collect()
        })
        .collect();
    (rate, pair_rate)
}

/// [`MotionProblem::link_scene_clearance`] at one configuration, computed
/// per link on demand.
#[derive(Default)]
pub(crate) struct HullClearance {
    frames: Option<Vec<DAffine3>>,
    links: Vec<Option<f64>>,
}

impl HullClearance {
    pub(crate) fn of(
        &mut self,
        p: &MotionProblem,
        q: &[f64],
        link: usize,
        warm: &mut WarmStarts,
    ) -> f64 {
        let frames = self.frames.get_or_insert_with(|| p.chain.link_frames(q));
        if self.links.len() < frames.len() {
            self.links.resize(frames.len(), None);
        }
        *self.links[link].get_or_insert_with(|| p.link_scene_clearance(frames, link, warm))
    }
}

/// A lower bound (m) on the distance from box `b` to a hull inside the
/// sphere `c`, `r` and the box `world_box` (centre, half sizes).
fn box_gap(b: &crate::Aabb, c: DVec3, r: f64, (bc, bh): (DVec3, DVec3)) -> f64 {
    let centre = (b.min_m + b.max_m) / 2.0;
    let half = (b.max_m - b.min_m) / 2.0;
    let boxed = ((centre - bc).abs() - half - bh).max(DVec3::ZERO).length();
    (b.distance(c) - r).max(boxed)
}
