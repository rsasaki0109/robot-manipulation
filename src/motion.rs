//! Motion proposers, critics and the motion certifier.

use std::sync::Arc;

use glam::DVec3;
use robot_foresight::{
    Certificate, Certifier, Critic, ForecastSet, ForesightError, InferenceModel, ProposalContext,
    Proposer, Provenance, SplitMix64,
};
use serde::{Deserialize, Serialize};

use crate::timing::time_scale_clear_path;
use crate::{time_scale_path, JointTrajectory, MotionProblem, Sphere, TimeScaling};

/// Classical proposer: the straight joint-space path, retimed around the
/// forecast.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DirectJointProposer {
    /// Retiming settings.
    pub scaling: TimeScaling,
}

impl Proposer<MotionProblem, JointTrajectory> for DirectJointProposer {
    fn name(&self) -> &str {
        "direct_joint"
    }
    fn provenance(&self) -> Provenance {
        Provenance::classical("direct_joint+time_scaling")
    }
    fn propose(
        &self,
        p: &MotionProblem,
        _: &mut ProposalContext,
    ) -> Result<Vec<JointTrajectory>, ForesightError> {
        p.validate()?;
        Ok(vec![time_scale_path(
            p,
            &[p.start_q.clone(), p.goal_q.clone()],
            &self.scaling,
        )?])
    }
}

/// Classical proposer: RRT-Connect around the static scene, shortcut
/// between random points of the path, then retimed around the forecast.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct RrtConnectProposer {
    /// Largest joint-space step (rad, Euclidean).
    pub step_rad: f64,
    /// Iteration budget.
    pub max_iterations: usize,
    /// Shortcut attempts.
    pub shortcut_iterations: usize,
    /// Largest step (rad) of the edge collision check. Edges are checked
    /// along their whole length whatever the value (see
    /// [`MotionProblem::segment_is_clear`]); smaller steps only add checks.
    pub check_resolution_rad: f64,
    /// Retiming settings.
    pub scaling: TimeScaling,
}

impl Default for RrtConnectProposer {
    fn default() -> Self {
        Self {
            step_rad: 1.5,
            max_iterations: 20_000,
            shortcut_iterations: 40,
            check_resolution_rad: 0.5,
            scaling: TimeScaling::default(),
        }
    }
}

/// Edges that pass within this distance (m) of the static margin count as
/// blocked in the search and the shortcuts. Proving that a grazing edge is
/// clear takes the continuous check ever smaller steps; giving up on it
/// costs a little path length and buys time, and leaves the planned path
/// some room.
const EDGE_SLACK_M: f64 = 0.002;
/// Shortcuts that save less joint motion (rad) are not worth checking.
const MIN_SAVING_RAD: f64 = 0.02;
/// Shortcut ends this close (rad) to a vertex move onto it.
const SNAP_RAD: f64 = 0.1;

fn dist(a: &[f64], b: &[f64]) -> f64 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}

fn steer(from: &[f64], to: &[f64], step: f64) -> Vec<f64> {
    let d = dist(from, to);
    if d <= step {
        return to.to_vec();
    }
    from.iter()
        .zip(to)
        .map(|(a, b)| a + (b - a) * step / d)
        .collect()
}

impl RrtConnectProposer {
    /// Whether the whole edge keeps more than the static margin, with
    /// `slack_m` to spare (see [`MotionProblem::segment_is_clear`]).
    fn edge_free_with(&self, p: &MotionProblem, a: &[f64], b: &[f64], slack_m: f64) -> bool {
        p.segment_keeps_slack(
            a,
            b,
            self.scaling.static_margin_m,
            self.check_resolution_rad,
            slack_m,
        )
    }

    #[cfg(test)]
    fn edge_free(&self, p: &MotionProblem, a: &[f64], b: &[f64]) -> bool {
        self.edge_free_with(p, a, b, EDGE_SLACK_M)
    }

    /// The slack edges of `p` keep: [`EDGE_SLACK_M`], less where the start
    /// or the goal is itself closer to contact (their own edges could not
    /// keep it).
    fn slack_for(&self, p: &MotionProblem) -> f64 {
        let room = |q: &[f64]| 0.25 * (p.static_clearance(q) - self.scaling.static_margin_m);
        EDGE_SLACK_M
            .min(room(&p.start_q))
            .min(room(&p.goal_q))
            .max(1e-5)
    }

    /// Extends `tree` towards `target`; returns the new node index.
    fn extend(
        &self,
        p: &MotionProblem,
        tree: &mut Vec<(Vec<f64>, usize)>,
        target: &[f64],
        slack_m: f64,
    ) -> Option<usize> {
        let near = (0..tree.len())
            .min_by(|&i, &j| dist(&tree[i].0, target).total_cmp(&dist(&tree[j].0, target)))?;
        let q = steer(&tree[near].0, target, self.step_rad);
        if !self.edge_free_with(p, &tree[near].0, &q, slack_m) {
            return None;
        }
        tree.push((q, near));
        Some(tree.len() - 1)
    }

    fn branch(tree: &[(Vec<f64>, usize)], mut i: usize) -> Vec<Vec<f64>> {
        let mut out = vec![tree[i].0.clone()];
        while i != 0 {
            i = tree[i].1;
            out.push(tree[i].0.clone());
        }
        out
    }

    /// Geometric path around the static scene.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::NoSolution`] when the budget runs out.
    pub fn geometric_path(
        &self,
        p: &MotionProblem,
        rng: &mut SplitMix64,
    ) -> Result<Vec<Vec<f64>>, ForesightError> {
        Ok(self
            .detour(p, rng)?
            .unwrap_or_else(|| vec![p.start_q.clone(), p.goal_q.clone()]))
    }

    /// [`Self::geometric_path`], or `None` when the straight joint path is
    /// clear (it is then the path).
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::NoSolution`] when the budget runs out.
    fn detour(
        &self,
        p: &MotionProblem,
        rng: &mut SplitMix64,
    ) -> Result<Option<Vec<Vec<f64>>>, ForesightError> {
        let slack = self.slack_for(p);
        if self.edge_free_with(p, &p.start_q, &p.goal_q, slack) {
            return Ok(None);
        }
        // no edge leaves an end within the margin: the search could only
        // spend its budget
        for (q, which) in [(&p.start_q, "start"), (&p.goal_q, "goal")] {
            if p.static_clearance(q) <= self.scaling.static_margin_m {
                return Err(ForesightError::NoSolution(format!(
                    "the {which} is within the static margin"
                )));
            }
        }
        let mut a = vec![(p.start_q.clone(), 0usize)];
        let mut b = vec![(p.goal_q.clone(), 0usize)];
        let mut a_is_start = true;
        for _ in 0..self.max_iterations {
            let sample: Vec<f64> = p
                .chain
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            if let Some(new) = self.extend(p, &mut a, &sample, slack) {
                let target = a[new].0.clone();
                // Connect: grow the other tree towards the new node.
                while let Some(i) = self.extend(p, &mut b, &target, slack) {
                    if dist(&b[i].0, &target) < 1e-9 {
                        let mut path = Self::branch(&a, new);
                        path.reverse();
                        path.extend(Self::branch(&b, i).into_iter().skip(1));
                        if !a_is_start {
                            path.reverse();
                        }
                        return Ok(Some(self.shortcut(p, path, rng, slack)));
                    }
                }
            }
            std::mem::swap(&mut a, &mut b);
            a_is_start = !a_is_start;
        }
        Err(ForesightError::NoSolution(
            "RRT-Connect budget exhausted".into(),
        ))
    }

    /// Random shortcuts between points anywhere on the path (not only its
    /// vertices, which RRT-Connect leaves few of), kept when they are shorter
    /// and clear, then a pass dropping every vertex whose neighbours see each
    /// other.
    fn shortcut(
        &self,
        p: &MotionProblem,
        mut path: Vec<Vec<f64>>,
        rng: &mut SplitMix64,
        slack_m: f64,
    ) -> Vec<Vec<f64>> {
        for _ in 0..self.shortcut_iterations {
            if path.len() < 3 {
                break;
            }
            // arc length at each vertex
            let mut at = vec![0.0];
            for w in path.windows(2) {
                at.push(at.last().unwrap() + dist(&w[0], &w[1]));
            }
            let total = *at.last().unwrap();
            let (mut t1, mut t2) = (rng.next_f64() * total, rng.next_f64() * total);
            if t1 > t2 {
                std::mem::swap(&mut t1, &mut t2);
            }
            let seg = |t: f64| at.partition_point(|&x| x <= t).clamp(1, path.len() - 1) - 1;
            let (i1, i2) = (seg(t1), seg(t2));
            if i1 == i2 {
                continue;
            }
            let point = |i: usize, t: f64| -> Vec<f64> {
                let len = at[i + 1] - at[i];
                let s = if len > 0.0 { (t - at[i]) / len } else { 0.0 };
                path[i]
                    .iter()
                    .zip(&path[i + 1])
                    .map(|(x, y)| x + (y - x) * s)
                    .collect()
            };
            // snap to a vertex nearby: fewer vertices to retime and check
            let t1 = if t1 - at[i1] < SNAP_RAD { at[i1] } else { t1 };
            let t2 = if at[i2 + 1] - t2 < SNAP_RAD {
                at[i2 + 1]
            } else {
                t2
            };
            let (a, b) = (point(i1, t1), point(i2, t2));
            if dist(&a, &b) > (t2 - t1) - MIN_SAVING_RAD {
                continue;
            }
            if self.edge_free_with(p, &a, &b, slack_m) {
                let mut next = path[..=i1].to_vec();
                if dist(&a, &path[i1]) > 1e-9 {
                    next.push(a);
                }
                if dist(&b, &path[i2 + 1]) > 1e-9 {
                    next.push(b);
                }
                next.extend_from_slice(&path[i2 + 1..]);
                path = next;
            }
        }
        let mut i = 1;
        while i + 1 < path.len() {
            if self.edge_free_with(p, &path[i - 1], &path[i + 1], slack_m) {
                path.remove(i);
            } else {
                i += 1;
            }
        }
        path
    }
}

impl Proposer<MotionProblem, JointTrajectory> for RrtConnectProposer {
    fn name(&self) -> &str {
        "rrt_connect"
    }
    fn provenance(&self) -> Provenance {
        Provenance::classical("rrt_connect+time_scaling")
    }
    fn propose(
        &self,
        p: &MotionProblem,
        ctx: &mut ProposalContext,
    ) -> Result<Vec<JointTrajectory>, ForesightError> {
        p.validate()?;
        let path = self.geometric_path(p, &mut ctx.rng)?;
        // every edge of it was found clear of the margin (with slack to
        // spare) by the search or the shortcuts
        Ok(vec![time_scale_clear_path(p, &path, &self.scaling)?])
    }
}

/// [`RrtConnectProposer`] beside [`DirectJointProposer`]: proposes nothing
/// when the straight joint path is clear, as RRT-Connect would only
/// propose that path again, retimed the same way (the search's edges keep
/// a little more slack, so a straight path it finds clear the direct
/// proposer finds clear too). Saves retiming, pricing and certifying the
/// same trajectory twice on most queries.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct DetourProposer {
    /// The search.
    pub rrt: RrtConnectProposer,
}

impl Proposer<MotionProblem, JointTrajectory> for DetourProposer {
    fn name(&self) -> &str {
        "rrt_connect"
    }
    fn provenance(&self) -> Provenance {
        self.rrt.provenance()
    }
    fn propose(
        &self,
        p: &MotionProblem,
        ctx: &mut ProposalContext,
    ) -> Result<Vec<JointTrajectory>, ForesightError> {
        p.validate()?;
        let Some(path) = self.rrt.detour(p, &mut ctx.rng)? else {
            return Err(ForesightError::NoSolution(
                "the straight path is clear: left to direct_joint".into(),
            ));
        };
        Ok(vec![time_scale_clear_path(p, &path, &self.rrt.scaling)?])
    }
}

/// RRT-Connect around where predicted agents will be: each agent's
/// forecast positions over the next `window_s` (every 0.05 s, every mode;
/// half or a quarter as far ahead where they would reach the start or the
/// goal) become static spheres, grown by the agent's uncertainty and
/// `margin_m`, and the path found among them is retimed against the
/// forecast itself. Where the straight path waits for a hand to leave,
/// this one goes around it; the pipeline keeps whichever arrives first.
/// Proposes nothing without agents, or when the straight path already
/// keeps clear of them.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ForecastDetourProposer {
    /// The search.
    pub rrt: RrtConnectProposer,
    /// How far ahead (s) agents' positions are kept clear of.
    pub window_s: f64,
    /// Clearance (m) kept from them beyond their radius and 3 sigma.
    pub margin_m: f64,
}

impl Default for ForecastDetourProposer {
    fn default() -> Self {
        Self {
            rrt: RrtConnectProposer::default(),
            window_s: 4.0,
            margin_m: 0.02,
        }
    }
}

impl ForecastDetourProposer {
    /// `p` without its forecast, the agents' places over the next
    /// `window_s` added to its scene as spheres.
    fn occupied(&self, p: &MotionProblem, window_s: f64) -> MotionProblem {
        let mut scene = (*p.scene).clone();
        let f = &p.forecast;
        let end = p.start_t_s + window_s.min(f.horizon_s.max(0.0));
        for a in &f.agents {
            for mode in &a.modes {
                let mut last: Option<DVec3> = None;
                let mut t = p.start_t_s;
                while t <= end + 1e-9 {
                    if let Some(c) = mode.position_at(t) {
                        if last.is_none_or(|l| l.distance(c) > 0.01) {
                            let radius_m =
                                a.radius_m + 3.0 * a.sigma_at(f.created_at_s, t) + self.margin_m;
                            scene.spheres.push(Sphere {
                                center_m: c,
                                radius_m,
                            });
                            last = Some(c);
                        }
                    }
                    t += 0.05;
                }
            }
        }
        MotionProblem {
            scene: Arc::new(scene),
            forecast: Arc::new(ForecastSet::empty(f.created_at_s)),
            ..p.clone()
        }
    }
}

impl Proposer<MotionProblem, JointTrajectory> for ForecastDetourProposer {
    fn name(&self) -> &str {
        "forecast_detour"
    }
    fn provenance(&self) -> Provenance {
        self.rrt.provenance()
    }
    fn propose(
        &self,
        p: &MotionProblem,
        ctx: &mut ProposalContext,
    ) -> Result<Vec<JointTrajectory>, ForesightError> {
        p.validate()?;
        if p.forecast.agents.is_empty() {
            return Err(ForesightError::NoSolution("no agents to go around".into()));
        }
        // where an agent will reach the start or the goal within the
        // window, look less far ahead (the retiming still sees it all)
        let Some(around) = [1.0, 0.5, 0.25].iter().find_map(|k| {
            let around = self.occupied(p, k * self.window_s);
            (around.static_clearance(&p.start_q) > 0.0 && around.static_clearance(&p.goal_q) > 0.0)
                .then_some(around)
        }) else {
            return Err(ForesightError::NoSolution(
                "the start or the goal is where an agent will soon be".into(),
            ));
        };
        let Some(path) = self.rrt.detour(&around, &mut ctx.rng)? else {
            return Err(ForesightError::NoSolution(
                "the straight path keeps clear of the agents: left to direct_joint".into(),
            ));
        };
        // clear of the scene (a subset of `around`'s): only the forecast
        // is left to time it against
        Ok(vec![time_scale_clear_path(p, &path, &self.rrt.scaling)?])
    }
}

/// Learned proposer: a motion prior predicts a via configuration; the path
/// start -> via -> goal is retimed around the forecast.
///
/// Model input (`2 * dof + 3`): start configuration, goal configuration,
/// and the position of the nearest predicted agent relative to the arm base
/// at the start time (`[10, 10, 10]` with none). Output (`dof`): the via
/// configuration, clamped to the joint limits.
#[derive(Clone, Debug)]
pub struct LearnedViaPointProposer<M> {
    /// The motion prior.
    pub model: M,
    /// Retiming settings.
    pub scaling: TimeScaling,
}

impl<M: InferenceModel> LearnedViaPointProposer<M> {
    /// Wraps a model for an arm with `dof` joints.
    ///
    /// # Errors
    ///
    /// Returns [`ForesightError::InvalidConfig`] for a mismatched shape.
    pub fn new(model: M, dof: usize) -> Result<Self, ForesightError> {
        let s = model.spec();
        if s.input_dim != 2 * dof + 3 || s.output_dim != dof {
            return Err(ForesightError::InvalidConfig(format!(
                "motion prior `{}` must map {} -> {dof}",
                s.model_id,
                2 * dof + 3
            )));
        }
        Ok(Self {
            model,
            scaling: TimeScaling::default(),
        })
    }
}

impl<M: InferenceModel> Proposer<MotionProblem, JointTrajectory> for LearnedViaPointProposer<M> {
    fn name(&self) -> &str {
        "learned_via_point"
    }
    fn provenance(&self) -> Provenance {
        Provenance::learned(&self.model.spec().model_id).then(Provenance::classical("time_scaling"))
    }
    fn propose(
        &self,
        p: &MotionProblem,
        _: &mut ProposalContext,
    ) -> Result<Vec<JointTrajectory>, ForesightError> {
        p.validate()?;
        let base = p.chain.base.translation;
        let agent = p
            .forecast
            .agents
            .iter()
            .filter_map(|a| a.modes.first().and_then(|m| m.position_at(p.start_t_s)))
            .min_by(|x, y| x.distance(base).total_cmp(&y.distance(base)))
            .map_or(DVec3::splat(10.0), |x| x - base);
        let input: Vec<f32> = p
            .start_q
            .iter()
            .chain(&p.goal_q)
            .copied()
            .chain([agent.x, agent.y, agent.z])
            .map(|v| v as f32)
            .collect();
        let via: Vec<f64> = self
            .model
            .infer(&input)?
            .into_iter()
            .map(f64::from)
            .collect();
        let via = p.chain.clamp(&via);
        Ok(vec![time_scale_path(
            p,
            &[p.start_q.clone(), via, p.goal_q.clone()],
            &self.scaling,
        )?])
    }
}

/// Hard checks: start, goal, joint and velocity limits, static clearance
/// and forecast risk sampled every `sample_dt_s`, plus `hold_s` at the goal.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotionCertifier {
    /// Sampling interval (s).
    pub sample_dt_s: f64,
    /// Time (s) the goal configuration must stay safe after arrival.
    pub hold_s: f64,
}

impl Default for MotionCertifier {
    fn default() -> Self {
        Self {
            sample_dt_s: 0.05,
            hold_s: 0.5,
        }
    }
}

impl Certifier<MotionProblem, JointTrajectory> for MotionCertifier {
    fn name(&self) -> &str {
        "motion_certifier"
    }

    fn certify(&self, p: &MotionProblem, s: &JointTrajectory) -> Certificate {
        let reject = |reason: &str, t: f64| Certificate::Rejected {
            reason: reason.to_owned(),
            at_time_s: Some(t),
        };
        let (Some(first), Some(last)) = (s.waypoints.first(), s.waypoints.last()) else {
            return reject("empty trajectory", p.start_t_s);
        };
        if dist(&first.q, &p.start_q) > 1e-6 || (first.t_s - p.start_t_s).abs() > 1e-6 {
            return reject("does not start at the start state", first.t_s);
        }
        if dist(&last.q, &p.goal_q) > 1e-6 {
            return reject("does not reach the goal", last.t_s);
        }
        for w in s.waypoints.windows(2) {
            if !p.chain.within_limits(&w[1].q) {
                return reject("joint limits", w[1].t_s);
            }
            if w[1].t_s - w[0].t_s + 1e-9 < p.min_time_s(&w[0].q, &w[1].q) {
                return reject("velocity limits", w[0].t_s);
            }
        }
        let t_end = s.end_t_s() + self.hold_s;
        let n = ((t_end - first.t_s) / self.sample_dt_s).ceil() as usize;
        let mut margin = f64::INFINITY;
        let mut spheres = Vec::new();
        let mut warm = crate::hull::WarmStarts::default();
        for k in 0..=n {
            let t = (first.t_s + k as f64 * self.sample_dt_s).min(t_end);
            let Some(q) = s.q_at(t) else { break };
            p.chain.collision_spheres_into(&q, &mut spheres);
            let clear = p.static_clearance_warm(&q, &spheres, &mut warm);
            if clear <= 0.0 {
                return reject("static collision", t);
            }
            if p.risk_of(&spheres, t) > p.risk_threshold {
                return reject("predicted collision risk above threshold", t);
            }
            margin = margin.min(clear).min(p.agent_clearance_of(&spheres, t));
        }
        Certificate::Certified { margin }
    }
}

/// Arrival time after the start (s).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotionDurationCritic;

impl Critic<MotionProblem, JointTrajectory> for MotionDurationCritic {
    fn name(&self) -> &str {
        "duration_s"
    }
    fn provenance(&self) -> Provenance {
        Provenance::classical("duration")
    }
    fn cost(&self, p: &MotionProblem, s: &JointTrajectory) -> Result<f64, ForesightError> {
        Ok(s.end_t_s() - p.start_t_s)
    }
}

/// Joint-space path length (rad).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct JointPathLengthCritic;

impl Critic<MotionProblem, JointTrajectory> for JointPathLengthCritic {
    fn name(&self) -> &str {
        "joint_path_rad"
    }
    fn provenance(&self) -> Provenance {
        Provenance::classical("joint_path_length")
    }
    fn cost(&self, _: &MotionProblem, s: &JointTrajectory) -> Result<f64, ForesightError> {
        Ok(s.path_length_rad())
    }
}

/// Time-integrated largest per-sphere collision probability (s).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct MotionRiskCritic {
    /// Sampling interval (s).
    pub sample_dt_s: f64,
}

impl Default for MotionRiskCritic {
    fn default() -> Self {
        Self { sample_dt_s: 0.05 }
    }
}

impl Critic<MotionProblem, JointTrajectory> for MotionRiskCritic {
    fn name(&self) -> &str {
        "integrated_risk_s"
    }
    fn provenance(&self) -> Provenance {
        Provenance::classical("forecast_risk")
    }
    fn cost(&self, p: &MotionProblem, s: &JointTrajectory) -> Result<f64, ForesightError> {
        let n = (s.duration_s() / self.sample_dt_s).ceil() as usize;
        Ok((0..=n)
            .filter_map(|k| {
                let t = s.start_t_s() + k as f64 * self.sample_dt_s;
                s.q_at(t).map(|q| p.risk(&q, t) * self.sample_dt_s)
            })
            .sum())
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use glam::DVec3;
    use robot_foresight::{ForecastSet, SplitMix64};

    use super::*;
    use crate::{Aabb, ManipScene, SerialChain, Sphere};

    fn cluttered(rng: &mut SplitMix64) -> MotionProblem {
        let mut v = || {
            DVec3::new(
                rng.uniform(-0.8, 0.8),
                rng.uniform(-0.8, 0.8),
                rng.uniform(-0.6, 0.8),
            )
        };
        let spheres = (0..4)
            .map(|_| Sphere {
                center_m: v(),
                radius_m: 0.12,
            })
            .collect();
        let boxes = (0..4)
            .map(|_| {
                let c = v();
                Aabb {
                    min_m: c - DVec3::splat(0.1),
                    max_m: c + DVec3::splat(0.1),
                }
            })
            .collect();
        MotionProblem {
            chain: Arc::new(SerialChain::six_dof_arm(DVec3::ZERO)),
            scene: Arc::new(ManipScene { spheres, boxes }),
            forecast: Arc::new(ForecastSet::empty(0.0)),
            start_q: vec![0.0; 6],
            goal_q: vec![0.0; 6],
            start_t_s: 0.0,
            risk_threshold: 0.01,
            max_duration_s: 10.0,
        }
    }

    fn random_q(p: &MotionProblem, rng: &mut SplitMix64) -> Vec<f64> {
        p.chain
            .joints
            .iter()
            .map(|j| rng.uniform(j.lower, j.upper))
            .collect()
    }

    /// The reference: check samples `step_rad` apart.
    fn edge_free_sampled(
        p: &MotionProblem,
        a: &[f64],
        b: &[f64],
        margin: f64,
        step_rad: f64,
    ) -> bool {
        let n = (dist(a, b) / step_rad).ceil().max(1.0) as usize;
        (0..=n).all(|k| {
            let u = k as f64 / n as f64;
            let q: Vec<f64> = a.iter().zip(b).map(|(x, y)| x + (y - x) * u).collect();
            p.static_clearance(&q) > margin
        })
    }

    #[test]
    fn continuous_edge_check_is_sound_and_tight() {
        let mut rng = SplitMix64::new(7);
        let (mut free, mut blocked, mut only_continuous_blocks, mut grid_misses) = (0, 0, 0, 0);
        for margin in [0.0, 0.03] {
            let rrt = RrtConnectProposer {
                scaling: TimeScaling {
                    static_margin_m: margin,
                    ..TimeScaling::default()
                },
                ..RrtConnectProposer::default()
            };
            for _ in 0..24 {
                let p = cluttered(&mut rng);
                for _ in 0..25 {
                    let a = random_q(&p, &mut rng);
                    // short and long edges
                    let b: Vec<f64> = if rng.uniform(0.0, 1.0) < 0.5 {
                        random_q(&p, &mut rng)
                    } else {
                        a.iter().map(|x| x + rng.uniform(-0.3, 0.3)).collect()
                    };
                    let dense = edge_free_sampled(&p, &a, &b, margin, 0.004);
                    let clear = rrt.edge_free(&p, &a, &b);
                    // never clear where a dense sample collides
                    assert!(!clear || dense, "{a:?} -> {b:?}");
                    if clear {
                        free += 1;
                    } else {
                        blocked += 1;
                        only_continuous_blocks += usize::from(dense);
                    }
                    // what a 0.05 rad grid alone would have let through
                    grid_misses +=
                        usize::from(!dense && edge_free_sampled(&p, &a, &b, margin, 0.05));
                }
            }
        }
        assert!(
            free > 200 && blocked > 200,
            "free {free}, blocked {blocked}"
        );
        // blocked only by the 0.01 mm slack or between dense samples: rare
        assert!(
            only_continuous_blocks * 50 < blocked,
            "{only_continuous_blocks} of {blocked}"
        );
        assert!(
            grid_misses > 0,
            "the sampled check this replaces missed nothing here"
        );
    }

    #[test]
    fn detour_proposer_leaves_straight_paths_and_matches_rrt_connect() {
        let arm = Arc::new(crate::tuning::panda());
        let scenes = crate::tuning::panda_scenes();
        let (rrt, detour) = (RrtConnectProposer::default(), DetourProposer::default());
        let mut rng = SplitMix64::new(4);
        let (mut straight, mut searched) = (0, 0);
        for (_, boxes) in &scenes {
            let mut n = 0;
            while n < 12 {
                let random = |rng: &mut SplitMix64| -> Vec<f64> {
                    arm.joints
                        .iter()
                        .map(|j| rng.uniform(j.lower, j.upper))
                        .collect()
                };
                let (a, b) = (random(&mut rng), random(&mut rng));
                let p = crate::tuning::static_problem(&arm, boxes, a.clone(), b.clone());
                if p.static_clearance(&a) <= 0.0 || p.static_clearance(&b) <= 0.0 {
                    continue;
                }
                n += 1;
                let ctx = || ProposalContext {
                    rng: SplitMix64::new(n),
                };
                let full = rrt.propose(&p, &mut ctx());
                match detour.propose(&p, &mut ctx()) {
                    Err(ForesightError::NoSolution(e)) if e.contains("straight path is clear") => {
                        // RRT-Connect proposes the straight path, which the
                        // direct proposer proposes too
                        let path = full.unwrap().remove(0);
                        let direct = DirectJointProposer::default().propose(&p, &mut ctx());
                        assert_eq!(path, direct.unwrap().remove(0));
                        straight += 1;
                    }
                    got => {
                        assert_eq!(got.ok(), full.ok());
                        searched += 1;
                    }
                }
            }
        }
        assert!(
            straight > 3 && searched > 3,
            "straight {straight}, searched {searched}"
        );
    }

    #[test]
    fn continuous_edge_check_is_sound_with_capsules_and_self_collision() {
        // the bundled Panda: capsules on origin-placed joints, SRDF pairs
        let arm = Arc::new(crate::tuning::panda());
        let scenes = crate::tuning::panda_scenes();
        let mut rng = SplitMix64::new(9);
        let (mut free, mut blocked, mut self_blocked) = (0, 0, 0);
        for (k, (_, boxes)) in scenes.iter().enumerate() {
            // with the scene and with self-collision alone
            for boxes in [&boxes[..], &[]] {
                for margin in [0.0, 0.01] {
                    for _ in 0..60 {
                        let random = |rng: &mut SplitMix64| -> Vec<f64> {
                            arm.joints
                                .iter()
                                .map(|j| rng.uniform(j.lower, j.upper))
                                .collect()
                        };
                        let a = random(&mut rng);
                        let b: Vec<f64> = if rng.uniform(0.0, 1.0) < 0.5 {
                            random(&mut rng)
                        } else {
                            a.iter().map(|x| x + rng.uniform(-0.4, 0.4)).collect()
                        };
                        let p = crate::tuning::static_problem(&arm, boxes, a.clone(), b.clone());
                        // no step cap: only the clearance bounds decide the steps
                        let clear = p.segment_is_clear(&a, &b, margin, 1e3);
                        assert!(
                            !clear || edge_free_sampled(&p, &a, &b, margin, 0.002),
                            "scene {k}: {a:?} -> {b:?}"
                        );
                        if clear {
                            free += 1;
                        } else {
                            blocked += 1;
                            self_blocked += usize::from(boxes.is_empty());
                        }
                    }
                }
            }
        }
        assert!(
            free > 100 && blocked > 100 && self_blocked > 20,
            "free {free}, blocked {blocked} (self {self_blocked})"
        );
    }

    #[test]
    fn motion_rates_bound_sphere_and_self_gap_motion() {
        let arm = crate::tuning::panda();
        let capsules_only = SerialChain {
            hulls: Vec::new(),
            ..arm.clone()
        };
        let table = arm.reach_table();
        let mut rng = SplitMix64::new(12);
        let (mut sa, mut ca, mut sb, mut cb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        let (mut tightest, mut hull_pairs): (f64, usize) = (0.0, 0);
        // exact distance between the hulls of two URDF links
        let exact = |frames: &[glam::DAffine3], (a, b): (&String, &String)| {
            let placed = |name: &String| -> Vec<Vec<DVec3>> {
                arm.hulls
                    .iter()
                    .filter(|h| &h.link_name == name)
                    .map(|h| {
                        h.vertices_m
                            .iter()
                            .map(|v| frames[h.link].transform_point3(*v))
                            .collect()
                    })
                    .collect()
            };
            let (pa, pb) = (placed(a), placed(b));
            let mut d = f64::INFINITY;
            for x in &pa {
                for y in &pb {
                    d = d.min(crate::hull::hull_distance(x, y));
                }
            }
            d
        };
        for _ in 0..3000 {
            let a: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            let b: Vec<f64> = a.iter().map(|x| x + rng.uniform(-0.1, 0.1)).collect();
            let (rate, pair_rate) = crate::problem::motion_rates(&table, &a, &b);
            arm.collision_spheres_with_carriers_into(&a, &mut sa, &mut ca);
            arm.collision_spheres_with_carriers_into(&b, &mut sb, &mut cb);
            for ((x, y), &c) in sa.iter().zip(&sb).zip(&ca) {
                let moved = x.center_m.distance(y.center_m);
                assert!(moved <= rate[c], "{moved} > {}", rate[c]);
            }
            // hull vertices move within their link's rate
            let (fa, fb) = (arm.link_frames(&a), arm.link_frames(&b));
            for h in &arm.hulls {
                for v in &h.vertices_m {
                    let moved = fa[h.link]
                        .transform_point3(*v)
                        .distance(fb[h.link].transform_point3(*v));
                    assert!(moved <= rate[h.link], "{moved} > {}", rate[h.link]);
                }
            }
            // capsule gaps, and hull distances where both ends use them,
            // shrink within the pair rate
            let (ca_gaps, cb_gaps) = (capsules_only.self_gaps(&a), capsules_only.self_gaps(&b));
            let (ha, hb) = (arm.self_gaps(&a), arm.self_gaps(&b));
            for k in 0..ca_gaps.len() {
                let (ga, c1, c2) = ca_gaps[k];
                let bound = pair_rate[c1.min(c2)][c1.max(c2)];
                let shrunk = ga - cb_gaps[k].0;
                assert!(shrunk <= bound, "{shrunk} > {bound} ({c1}, {c2})");
                tightest = tightest.max(shrunk / bound);
                // refined gaps are lower bounds of the exact hull distance
                // of the two URDF links (or of the capsule gap), and the
                // exact distance shrinks within the pair rate
                let (i, j) = arm.self_collision_pairs[k];
                let names = (&arm.capsules[i].link_name, &arm.capsules[j].link_name);
                let (ea, eb) = (exact(&fa, names), exact(&fb, names));
                assert!(ha[k].0 >= ga && hb[k].0 >= cb_gaps[k].0);
                assert!(ha[k].0 <= ga.max(ea) + 1e-9, "{} > {ea}", ha[k].0);
                assert!(hb[k].0 <= cb_gaps[k].0.max(eb) + 1e-9, "{} > {eb}", hb[k].0);
                if ea.is_finite() && ga < crate::HULL_REFINE_M {
                    hull_pairs += 1;
                    let shrunk = ea - eb;
                    assert!(shrunk <= bound, "hulls: {shrunk} > {bound} ({c1}, {c2})");
                }
            }
        }
        // the pair bound is not loose by an order of magnitude
        assert!(tightest > 0.3, "{tightest}");
        assert!(hull_pairs > 100, "{hull_pairs}");
    }

    #[test]
    fn hull_refined_clearance_is_a_lower_bound() {
        let arm = Arc::new(crate::tuning::panda());
        let mut rng = SplitMix64::new(21);
        let mut refined = 0;
        for (_, boxes) in crate::tuning::panda_scenes() {
            for _ in 0..1500 {
                let q: Vec<f64> = arm
                    .joints
                    .iter()
                    .map(|j| rng.uniform(j.lower, j.upper))
                    .collect();
                let p = crate::tuning::static_problem(&arm, &boxes, q.clone(), q.clone());
                let frames = arm.link_frames(&q);
                // exact distance from the hulls (the meshes) to the boxes
                let mut exact = f64::INFINITY;
                for h in &arm.hulls {
                    let v: Vec<DVec3> = h
                        .vertices_m
                        .iter()
                        .map(|x| frames[h.link].transform_point3(*x))
                        .collect();
                    for b in &boxes {
                        let corners: Vec<DVec3> = (0..8)
                            .map(|k| {
                                DVec3::new(
                                    if k & 1 == 0 { b.min_m.x } else { b.max_m.x },
                                    if k & 2 == 0 { b.min_m.y } else { b.max_m.y },
                                    if k & 4 == 0 { b.min_m.z } else { b.max_m.z },
                                )
                            })
                            .collect();
                        exact = exact.min(crate::hull::hull_distance(&v, &corners));
                    }
                }
                let spheres = arm.collision_spheres(&q);
                let capsules = spheres
                    .iter()
                    .map(|s| p.scene.clearance(s.center_m, s.radius_m))
                    .fold(f64::INFINITY, f64::min);
                // every sphere's refined clearance is at most the larger of
                // its own and its link's exact clearance, so their minimum
                // is at most the exact clearance of the arm
                let clear = p.static_clearance(&q);
                assert!(clear <= exact + 1e-9, "{clear} > {exact}");
                if capsules <= 0.0 && clear > 0.0 {
                    refined += 1;
                    // freed by the hulls: they really are clear of the boxes
                    assert!(exact > 0.0, "{clear} but the meshes touch a box");
                }
            }
        }
        assert!(refined > 20, "{refined}");
    }

    #[test]
    fn reach_table_bounds_sphere_motion() {
        let mut rng = SplitMix64::new(11);
        let p = cluttered(&mut rng);
        let table = p.chain.reach_table();
        let (mut sa, mut ca, mut sb, mut cb) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for _ in 0..2000 {
            let a = random_q(&p, &mut rng);
            let b: Vec<f64> = a.iter().map(|x| x + rng.uniform(-0.2, 0.2)).collect();
            p.chain
                .collision_spheres_with_carriers_into(&a, &mut sa, &mut ca);
            p.chain
                .collision_spheres_with_carriers_into(&b, &mut sb, &mut cb);
            assert_eq!(ca, cb);
            assert_eq!(sa, p.chain.collision_spheres(&a));
            for ((x, y), &c) in sa.iter().zip(&sb).zip(&ca) {
                let bound: f64 = table
                    .iter()
                    .zip(a.iter().zip(&b))
                    .map(|(row, (x, y))| row[c] * (y - x).abs())
                    .sum();
                let moved = x.center_m.distance(y.center_m);
                assert!(moved <= bound + 1e-12, "{moved} > {bound}");
            }
        }
    }
}
