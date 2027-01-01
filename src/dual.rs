//! Two arms planned together, in one configuration space.
//!
//! Each arm keeps its own [`MotionProblem`] (its chain, placed by its
//! `base`, its scene, start and goal). A motion of the pair is a straight
//! line in both arms' joints at once, so both arms start and stop together.
//! It is clear when each arm's own motion is clear of the scene and of
//! itself ([`MotionProblem::segment_is_clear`]), and the two arms keep more
//! than [`DualArmProblem::arm_margin_m`] between their collision bodies
//! along all of it, not only at samples.
//!
//! [`DualArmPlanner`] tries the straight motion first, then RRT-Connect in
//! the joined space (14 joints for two Pandas) with random shortcuts. The
//! result is a geometric path. [`DualArmPath::timed`] puts both arms on one
//! clock with [`retime_samples`].

use robot_foresight::{ForesightError, SplitMix64};
use serde::{Deserialize, Serialize};

use crate::problem::motion_rates;
use crate::{retime_samples, JointRateLimits, MotionProblem};

/// Two arms sharing a workspace.
#[derive(Clone, Debug)]
pub struct DualArmProblem {
    /// Each arm's own problem. Their chains' `base` places them in one
    /// world frame.
    pub arms: [MotionProblem; 2],
    /// Smallest gap (m) the two arms keep between their collision bodies
    /// ([`crate::SerialChain::gap_to`]).
    pub arm_margin_m: f64,
}

/// A configuration of both arms.
pub type DualQ = [Vec<f64>; 2];

fn joined(q: &DualQ) -> Vec<f64> {
    q[0].iter().chain(&q[1]).copied().collect()
}

fn split(v: &[f64], n0: usize) -> DualQ {
    [v[..n0].to_vec(), v[n0..].to_vec()]
}

fn dist(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}

/// The point `u` of the way from `a` to `b`: `b` itself at `u = 1`.
fn lerp(a: &[f64], b: &[f64], u: f64) -> Vec<f64> {
    if u >= 1.0 {
        return b.to_vec();
    }
    a.iter().zip(b).map(|(x, y)| x + (y - x) * u).collect()
}

impl DualArmProblem {
    /// Validates both arms' problems.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidInput`].
    pub fn validate(&self) -> Result<(), ForesightError> {
        self.arms[0].validate()?;
        self.arms[1].validate()?;
        if !self.arm_margin_m.is_finite() || self.arm_margin_m < 0.0 {
            return Err(ForesightError::InvalidInput("arm margin".into()));
        }
        Ok(())
    }

    /// Closest gap (m) between the two arms at `q`; negative when they
    /// overlap.
    #[must_use]
    pub fn arm_gap(&self, q: [&[f64]; 2]) -> f64 {
        self.arms[0].chain.gap_to(q[0], &self.arms[1].chain, q[1])
    }

    /// Whether `q` keeps more than `static_margin_m` from the scene and
    /// each arm from itself, and the arms more than the arm margin apart.
    #[must_use]
    pub fn is_clear(&self, q: [&[f64]; 2], static_margin_m: f64) -> bool {
        self.arms[0].static_clearance(q[0]) > static_margin_m
            && self.arms[1].static_clearance(q[1]) > static_margin_m
            && self.arm_gap(q) > self.arm_margin_m
    }

    /// Whether the straight motion `a -> b` of both arms together is clear
    /// along all of it: each arm's own motion keeps `static_margin_m`
    /// ([`MotionProblem::segment_is_clear`]), and the arms stay more than
    /// the arm margin apart.
    ///
    /// The arm-to-arm part is conservative advancement, as in the static
    /// check: along the motion no point of arm `i`'s collision bodies moves
    /// faster than `rate_i` per unit of the motion parameter (its reach
    /// table), so a gap `margin + s` stays above the margin for the next
    /// `s / (rate_0 + rate_1)` of the motion. Steps are at most
    /// `max_step_rad` of joint motion. Motions that come within 0.01 mm of
    /// the margin count as blocked.
    #[must_use]
    pub fn segment_is_clear(
        &self,
        a: [&[f64]; 2],
        b: [&[f64]; 2],
        static_margin_m: f64,
        max_step_rad: f64,
    ) -> bool {
        self.arms_stay_apart(a, b, max_step_rad)
            && self.arms[0].segment_is_clear(a[0], b[0], static_margin_m, max_step_rad)
            && self.arms[1].segment_is_clear(a[1], b[1], static_margin_m, max_step_rad)
    }

    /// The arm-to-arm half of [`Self::segment_is_clear`].
    ///
    /// Conservative advancement pair by pair: along the motion no point of
    /// a body of arm `i` moves faster than its carrier's rate (the reach
    /// table), so the gap between two bodies, `margin + s`, stays above the
    /// margin for the next `s / (rate_a + rate_b)` of the motion. The step
    /// is the smallest of these over all pairs: bodies near the bases move
    /// slowly and do not hold the step down as the hands would.
    #[must_use]
    pub fn arms_stay_apart(&self, a: [&[f64]; 2], b: [&[f64]; 2], max_step_rad: f64) -> bool {
        // samples first: an overlap there fails the motion at once, without
        // advancing up to it
        let n = (dist(a[0], b[0]).hypot(dist(a[1], b[1])) / 0.2).ceil() as usize;
        for k in 1..n {
            let u = k as f64 / n as f64;
            if self.arm_gap([&lerp(a[0], b[0], u), &lerp(a[1], b[1], u)]) <= self.arm_margin_m {
                return false;
            }
        }
        let rates = |i: usize| motion_rates(&self.arms[i].chain.reach_table(), a[i], b[i]).0;
        let (r0, r1) = (rates(0), rates(1));
        let length = dist(a[0], b[0]).hypot(dist(a[1], b[1]));
        let max_du = if length > 0.0 {
            (max_step_rad / length).max(1e-9)
        } else {
            1.0
        };
        let mut u = 0.0_f64;
        loop {
            let q0 = lerp(a[0], b[0], u);
            let q1 = lerp(a[1], b[1], u);
            let mut du = max_du;
            for (gap, c0, c1) in self.arms[0]
                .chain
                .pair_gaps_to(&q0, &self.arms[1].chain, &q1)
            {
                let slack = gap - self.arm_margin_m;
                if slack <= 1e-5 {
                    return false;
                }
                let speed = r0[c0] + r1[c1];
                if speed > 0.0 {
                    du = du.min(slack / speed);
                }
            }
            if u >= 1.0 {
                return true;
            }
            u = (u + du).min(1.0);
        }
    }
}

/// A geometric path of both arms: straight in both arms' joints between
/// consecutive configurations.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DualArmPath {
    /// Configurations of both arms, start to goal.
    pub path: Vec<DualQ>,
    /// How it was found: `"direct"` (the straight motion), `"via_point"`
    /// or `"rrt_connect"`.
    pub proposer: String,
}

impl DualArmPath {
    /// Joint motion of both arms along the path (rad, Euclidean in the
    /// joined space).
    #[must_use]
    pub fn length_rad(&self) -> f64 {
        self.path
            .windows(2)
            .map(|w| dist(&joined(&w[0]), &joined(&w[1])))
            .sum()
    }

    /// Both arms on one clock: the path sampled so that no joint moves
    /// more than `max_step_rad` between samples, and the time (s) at which
    /// to pass each sample ([`retime_samples`]): every joint of both arms
    /// within its `limits`, starting and ending at rest. Returns the
    /// samples of each arm and the times.
    #[must_use]
    pub fn timed(
        &self,
        limits: [&JointRateLimits; 2],
        dt_s: f64,
        max_step_rad: f64,
    ) -> ([Vec<Vec<f64>>; 2], Vec<f64>) {
        let mut s0 = vec![self.path[0][0].clone()];
        let mut s1 = vec![self.path[0][1].clone()];
        for w in self.path.windows(2) {
            let most = w[0][0]
                .iter()
                .zip(&w[1][0])
                .chain(w[0][1].iter().zip(&w[1][1]))
                .map(|(x, y)| (y - x).abs())
                .fold(0.0, f64::max);
            let n = (most / max_step_rad).ceil().max(1.0) as usize;
            for k in 1..=n {
                let u = k as f64 / n as f64;
                s0.push(lerp(&w[0][0], &w[1][0], u));
                s1.push(lerp(&w[0][1], &w[1][1], u));
            }
        }
        let times = retime_samples(&[&s0, &s1], &[limits[0], limits[1]], dt_s, &[]);
        ([s0, s1], times)
    }
}

/// Plans both arms together: the straight motion when it is clear; else a
/// detour through one via point near the straight motion's middle; else
/// RRT-Connect in the joined space. Then random shortcuts.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DualArmPlanner {
    /// Largest step (rad, Euclidean in the joined space) of the search.
    pub step_rad: f64,
    /// Iteration budget.
    pub max_iterations: usize,
    /// Via points tried before the search (see [`Self::plan`]).
    #[serde(default = "default_via_tries")]
    pub via_tries: usize,
    /// Shortcut attempts: straight joins between two random points
    /// anywhere along the path, kept when clear and shorter.
    pub shortcut_iterations: usize,
    /// Largest step (rad) of the edge checks (they are continuous whatever
    /// the value).
    pub check_resolution_rad: f64,
    /// Smallest clearance (m) from the scene and from each arm itself.
    pub static_margin_m: f64,
}

fn default_via_tries() -> usize {
    120
}

impl Default for DualArmPlanner {
    fn default() -> Self {
        Self {
            step_rad: 2.0,
            max_iterations: 20_000,
            via_tries: 120,
            shortcut_iterations: 10,
            check_resolution_rad: 0.5,
            static_margin_m: 0.0,
        }
    }
}

impl DualArmPlanner {
    fn edge(&self, p: &DualArmProblem, n0: usize, a: &[f64], b: &[f64]) -> bool {
        p.segment_is_clear(
            [&a[..n0], &a[n0..]],
            [&b[..n0], &b[n0..]],
            self.static_margin_m,
            self.check_resolution_rad,
        )
    }

    /// Plans from both arms' starts to both arms' goals.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidInput`] for an invalid problem, and
    /// [`ForesightError::NoSolution`] when the start or the goal is not
    /// clear (saying which arm, and why) or the budget runs out.
    pub fn plan(
        &self,
        p: &DualArmProblem,
        rng: &mut SplitMix64,
    ) -> Result<DualArmPath, ForesightError> {
        p.validate()?;
        let start: DualQ = [p.arms[0].start_q.clone(), p.arms[1].start_q.clone()];
        let goal: DualQ = [p.arms[0].goal_q.clone(), p.arms[1].goal_q.clone()];
        for (q, which) in [(&start, "start"), (&goal, "goal")] {
            for i in 0..2 {
                if p.arms[i].static_clearance(&q[i]) <= self.static_margin_m {
                    return Err(ForesightError::NoSolution(format!(
                        "arm {} at the {which} is in collision",
                        i + 1
                    )));
                }
            }
            let gap = p.arm_gap([&q[0], &q[1]]);
            if gap <= p.arm_margin_m {
                return Err(ForesightError::NoSolution(format!(
                    "the arms at the {which} are {:.1} cm apart, within the {:.1} cm margin",
                    100.0 * gap,
                    100.0 * p.arm_margin_m
                )));
            }
        }
        let n0 = start[0].len();
        let (s, g) = (joined(&start), joined(&goal));
        if self.edge(p, n0, &s, &g) {
            return Ok(DualArmPath {
                path: vec![start, goal],
                proposer: "direct".into(),
            });
        }
        let limits: Vec<(f64, f64)> = p
            .arms
            .iter()
            .flat_map(|a| a.chain.joints.iter().map(|j| (j.lower, j.upper)))
            .collect();
        if let Some(path) = self.via_point(p, n0, &s, &g, &limits, rng) {
            let path = self.shortcut(p, n0, path, rng);
            return Ok(DualArmPath {
                path: path.iter().map(|v| split(v, n0)).collect(),
                proposer: "via_point".into(),
            });
        }
        let mut a = vec![(s.clone(), 0usize)];
        let mut b = vec![(g.clone(), 0usize)];
        let mut a_is_start = true;
        let extend = |tree: &mut Vec<(Vec<f64>, usize)>, target: &[f64]| -> Option<usize> {
            let near = (0..tree.len())
                .min_by(|&i, &j| dist(&tree[i].0, target).total_cmp(&dist(&tree[j].0, target)))?;
            let d = dist(&tree[near].0, target);
            let q = if d <= self.step_rad {
                target.to_vec()
            } else {
                lerp(&tree[near].0, target, self.step_rad / d)
            };
            if !self.edge(p, n0, &tree[near].0, &q) {
                return None;
            }
            tree.push((q, near));
            Some(tree.len() - 1)
        };
        let branch = |tree: &[(Vec<f64>, usize)], mut i: usize| {
            let mut out = vec![tree[i].0.clone()];
            while i != 0 {
                i = tree[i].1;
                out.push(tree[i].0.clone());
            }
            out
        };
        for _ in 0..self.max_iterations {
            let sample: Vec<f64> = limits.iter().map(|&(lo, hi)| rng.uniform(lo, hi)).collect();
            if let Some(new) = extend(&mut a, &sample) {
                let target = a[new].0.clone();
                while let Some(i) = extend(&mut b, &target) {
                    if dist(&b[i].0, &target) < 1e-9 {
                        let mut path = branch(&a, new);
                        path.reverse();
                        path.extend(branch(&b, i).into_iter().skip(1));
                        if !a_is_start {
                            path.reverse();
                        }
                        let path = self.shortcut(p, n0, path, rng);
                        return Ok(DualArmPath {
                            path: path.iter().map(|v| split(v, n0)).collect(),
                            proposer: "rrt_connect".into(),
                        });
                    }
                }
            }
            std::mem::swap(&mut a, &mut b);
            a_is_start = !a_is_start;
        }
        Err(ForesightError::NoSolution(
            "RRT-Connect budget exhausted for the two arms".into(),
        ))
    }

    /// Detours through one via point: points drawn around the middle of
    /// the straight motion, the spread growing with each try; of the first
    /// few whose two edges are clear, the shortest. Most motions the arms
    /// cannot make straight need only a small detour, and this finds one
    /// close to the straight motion's length.
    fn via_point(
        &self,
        p: &DualArmProblem,
        n0: usize,
        s: &[f64],
        g: &[f64],
        limits: &[(f64, f64)],
        rng: &mut SplitMix64,
    ) -> Option<Vec<Vec<f64>>> {
        let mid = lerp(s, g, 0.5);
        let span = dist(s, g).max(0.2);
        let mut best: Option<(f64, Vec<f64>)> = None;
        let mut found = 0;
        for k in 0..self.via_tries {
            let sigma = span * 0.05 * (1.0 + 4.0 * k as f64 / self.via_tries as f64);
            let v: Vec<f64> = mid
                .iter()
                .zip(limits)
                .map(|(&m, &(lo, hi))| (m + sigma * rng.normal()).clamp(lo, hi))
                .collect();
            let len = dist(s, &v) + dist(&v, g);
            if best.as_ref().is_some_and(|(l, _)| len >= *l) {
                continue;
            }
            if self.edge(p, n0, s, &v) && self.edge(p, n0, &v, g) {
                best = Some((len, v));
                found += 1;
                if found == 3 {
                    break;
                }
            }
        }
        best.map(|(_, v)| vec![s.to_vec(), v, g.to_vec()])
    }

    /// Shortens a path: random shortcuts between points anywhere along it,
    /// kept when clear and shorter; then a pass dropping every vertex whose
    /// neighbours see each other. Every new edge is checked as the search's
    /// are.
    fn shortcut(
        &self,
        p: &DualArmProblem,
        n0: usize,
        mut path: Vec<Vec<f64>>,
        rng: &mut SplitMix64,
    ) -> Vec<Vec<f64>> {
        for _ in 0..self.shortcut_iterations {
            if path.len() < 3 {
                break;
            }
            let cum: Vec<f64> = std::iter::once(0.0)
                .chain(path.windows(2).scan(0.0, |acc, w| {
                    *acc += dist(&w[0], &w[1]);
                    Some(*acc)
                }))
                .collect();
            let total = cum[cum.len() - 1];
            let (mut s1, mut s2) = (rng.next_f64() * total, rng.next_f64() * total);
            if s1 > s2 {
                std::mem::swap(&mut s1, &mut s2);
            }
            // the segment holding each point, and the point
            let at = |s: f64| -> (usize, Vec<f64>) {
                let k = cum.partition_point(|&c| c <= s).clamp(1, path.len() - 1) - 1;
                let len = cum[k + 1] - cum[k];
                let u = if len > 0.0 { (s - cum[k]) / len } else { 0.0 };
                (k, lerp(&path[k], &path[k + 1], u))
            };
            let ((k1, a), (k2, b)) = (at(s1), at(s2));
            // only worth it when a vertex lies between the two points
            if k1 == k2 {
                continue;
            }
            let old = dist(&a, &path[k1 + 1]) + (cum[k2] - cum[k1 + 1]) + dist(&path[k2], &b);
            if dist(&a, &b) >= old - 1e-6 || !self.edge(p, n0, &a, &b) {
                continue;
            }
            let mut next = path[..=k1].to_vec();
            next.push(a);
            next.push(b);
            next.extend_from_slice(&path[k2 + 1..]);
            path = next;
        }
        let mut i = 1;
        while i + 1 < path.len() {
            if self.edge(p, n0, &path[i - 1], &path[i + 1]) {
                path.remove(i);
            } else {
                i += 1;
            }
        }
        path
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use glam::{DAffine3, DVec3};
    use robot_foresight::ForecastSet;

    use super::*;
    use crate::{Aabb, ManipScene};

    fn arm_at(y: f64, flip: bool) -> crate::SerialChain {
        let mut c = crate::tuning::panda();
        let rot = if flip {
            DAffine3::from_rotation_z(std::f64::consts::PI)
        } else {
            DAffine3::IDENTITY
        };
        c.base = DAffine3::from_translation(DVec3::new(0.0, y, 0.0)) * rot;
        c
    }

    fn problem(scene: ManipScene, start: DualQ, goal: DualQ, gap: f64) -> DualArmProblem {
        let scene = Arc::new(scene);
        let one = |chain: crate::SerialChain, s: &[f64], g: &[f64]| MotionProblem {
            chain: Arc::new(chain),
            scene: scene.clone(),
            forecast: Arc::new(ForecastSet::empty(0.0)),
            start_q: s.to_vec(),
            goal_q: g.to_vec(),
            start_t_s: 0.0,
            risk_threshold: 0.05,
            max_duration_s: 60.0,
        };
        DualArmProblem {
            arms: [
                one(arm_at(-0.45, false), &start[0], &goal[0]),
                one(arm_at(0.45, false), &start[1], &goal[1]),
            ],
            arm_margin_m: gap,
        }
    }

    /// Joint path of a two-arm path, sampled finely, every sample checked.
    fn samples(path: &DualArmPath) -> Vec<DualQ> {
        let mut out = vec![];
        for w in path.path.windows(2) {
            for k in 0..=200 {
                let u = f64::from(k) / 200.0;
                out.push([lerp(&w[0][0], &w[1][0], u), lerp(&w[0][1], &w[1][1], u)]);
            }
        }
        out
    }

    const READY: [f64; 7] = [0.0, -0.4, 0.0, -2.2, 0.0, 1.9, 0.785];

    /// Random queries whose straight motion makes the arms touch (both
    /// arms over one table, bases 0.9 m apart, facing the same way): every
    /// one is planned, and the plan keeps the arms apart at every one of
    /// 200 samples per edge.
    #[test]
    fn random_queries_where_the_arms_would_touch_are_planned_apart() {
        let mut table = ManipScene::default();
        table.boxes.push(Aabb {
            min_m: DVec3::new(0.25, -1.0, -0.4),
            max_m: DVec3::new(1.0, 1.0, -0.02),
        });
        let mut rng = SplitMix64::new(11);
        let lim: Vec<(f64, f64)> = crate::tuning::panda()
            .joints
            .iter()
            .map(|j| (j.lower, j.upper))
            .collect();
        let random = |rng: &mut SplitMix64| -> Vec<f64> {
            lim.iter().map(|&(lo, hi)| rng.uniform(lo, hi)).collect()
        };
        let (mut planned, mut tries) = (0, 0);
        while planned < 6 {
            tries += 1;
            assert!(tries < 20_000, "too few blocked queries");
            let start: DualQ = [random(&mut rng), random(&mut rng)];
            let goal: DualQ = [random(&mut rng), random(&mut rng)];
            let p = problem(table.clone(), start.clone(), goal.clone(), 0.02);
            if !p.is_clear([&start[0], &start[1]], 0.0) || !p.is_clear([&goal[0], &goal[1]], 0.0) {
                continue;
            }
            // only queries the arms would fail together: each arm's own
            // straight motion clear of the table, the pair's not
            let own = |i: usize| p.arms[i].segment_is_clear(&start[i], &goal[i], 0.0, 0.5);
            if !own(0)
                || !own(1)
                || p.arms_stay_apart([&start[0], &start[1]], [&goal[0], &goal[1]], 0.5)
            {
                continue;
            }
            // by default, and with the search alone (no via points)
            let search = DualArmPlanner {
                via_tries: 0,
                ..DualArmPlanner::default()
            };
            for (planner, proposers) in [
                (DualArmPlanner::default(), &["via_point", "rrt_connect"][..]),
                (search, &["rrt_connect"][..]),
            ] {
                let plan = planner.plan(&p, &mut rng).unwrap();
                assert!(
                    proposers.contains(&plan.proposer.as_str()),
                    "{}",
                    plan.proposer
                );
                for q in samples(&plan) {
                    assert!(p.arm_gap([&q[0], &q[1]]) > 0.02);
                    assert!(p.arms[0].static_clearance(&q[0]) > 0.0);
                    assert!(p.arms[1].static_clearance(&q[1]) > 0.0);
                }
                assert_eq!(plan.path.first().unwrap(), &start);
                assert_eq!(plan.path.last().unwrap(), &goal);
            }
            planned += 1;
        }
    }

    #[test]
    fn arms_stay_apart_is_never_fooled_by_a_thin_crossing() {
        // arm 1 sweeps its base joint across arm 2's reach while arm 2
        // holds out into the middle: some instant collides
        let out = [0.0, 0.9, 0.0, -1.0, 0.0, 1.9, 0.785];
        let a: DualQ = [
            [-1.2, 0.9, 0.0, -1.0, 0.0, 1.9, 0.785].to_vec(),
            out.to_vec(),
        ];
        let b: DualQ = [
            [1.6, 0.9, 0.0, -1.0, 0.0, 1.9, 0.785].to_vec(),
            out.to_vec(),
        ];
        let mut p = problem(ManipScene::default(), a.clone(), b.clone(), 0.0);
        p.arms[1].chain = Arc::new(arm_at(0.45, true));
        let sampled_hit = (0..=1000).any(|k| {
            let u = f64::from(k) / 1000.0;
            p.arm_gap([&lerp(&a[0], &b[0], u), &lerp(&a[1], &b[1], u)]) <= 0.0
        });
        let continuous = p.arms_stay_apart([&a[0], &a[1]], [&b[0], &b[1]], 10.0);
        // whenever a sample collides, the continuous check says so too
        assert!(!sampled_hit || !continuous);
    }

    #[test]
    fn reports_which_arm_starts_in_collision() {
        let mut scene = ManipScene::default();
        scene.boxes.push(Aabb {
            min_m: DVec3::new(0.3, 0.1, -0.2),
            max_m: DVec3::new(1.0, 0.8, 0.25),
        });
        let lowered = [0.0, 1.5, 0.0, -0.3, 0.0, 1.5, 0.785];
        let start: DualQ = [READY.to_vec(), lowered.to_vec()];
        let p = problem(scene, start.clone(), start, 0.02);
        let e = DualArmPlanner::default()
            .plan(&p, &mut SplitMix64::new(1))
            .unwrap_err();
        assert!(format!("{e}").contains("arm 2"), "{e}");
    }

    #[test]
    fn timed_puts_both_arms_on_one_clock_within_limits() {
        let path = DualArmPath {
            path: vec![
                [READY.to_vec(), READY.to_vec()],
                [
                    [0.5, -0.4, 0.0, -2.2, 0.0, 1.9, 0.785].to_vec(),
                    [-1.0, -0.2, 0.0, -2.0, 0.0, 1.9, 0.785].to_vec(),
                ],
            ],
            proposer: "direct".into(),
        };
        let lim = JointRateLimits::panda();
        let dt = 0.01;
        let ([s0, s1], t) = path.timed([&lim, &lim], dt, 0.01);
        assert_eq!(s0.len(), t.len());
        assert_eq!(s1.len(), t.len());
        for k in 1..t.len() {
            let h = t[k] - t[k - 1];
            for (s, l) in [(&s0, &lim), (&s1, &lim)] {
                for j in 0..7 {
                    assert!((s[k][j] - s[k - 1][j]).abs() / h <= l.velocity[j] * (1.0 + 1e-6));
                }
            }
        }
        // arm 2 moves 1 rad on joint 1: at least 1 / 2.175 s
        assert!(*t.last().unwrap() > 1.0 / 2.175);
    }
}
