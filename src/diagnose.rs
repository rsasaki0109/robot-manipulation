//! Why a motion problem is hard or impossible: what the arm touches at
//! the start and goal, which joints are outside their limits, what blocks
//! the straight joint motion and how cramped the start and goal are.

use glam::DVec3;
use robot_foresight::SplitMix64;
use serde::{Deserialize, Serialize};

use crate::chain::segment_distance;
use crate::hull::WarmStarts;
use crate::problem::{HullClearance, MotionProblem};

/// One body of the arm touching something.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Contact {
    /// The arm's body: its URDF link, or `link k` without capsules.
    pub link: String,
    /// What it touches: `box k` or `sphere k` of the scene (indexes into
    /// [`crate::ManipScene`]), or another link of the arm.
    pub obstacle: String,
    /// How far (m) the capsule model overlaps it: an estimate, the exact
    /// geometry decides whether they touch at all.
    pub depth_m: f64,
}

/// A configuration of the problem that is not allowed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LimitViolation {
    /// `start` or `goal`.
    pub at: String,
    /// The joint's name.
    pub joint: String,
    /// Its value (rad or m).
    pub value: f64,
    /// Its lower limit.
    pub lower: f64,
    /// Its upper limit.
    pub upper: f64,
}

/// A stretch of the straight joint motion from start to goal that collides.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BlockedStretch {
    /// Where it begins and ends, as fractions (0 start, 1 goal) of the
    /// motion.
    pub from: f64,
    /// See `from`.
    pub to: f64,
    /// What touches what where the overlap is deepest.
    pub contacts: Vec<Contact>,
}

/// Why planning a [`MotionProblem`] fails, or what makes it hard, from
/// [`MotionProblem::diagnose`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Diagnosis {
    /// Joints of the start or goal outside their limits.
    pub outside_limits: Vec<LimitViolation>,
    /// What the arm touches at the start.
    pub start: Vec<Contact>,
    /// What the arm touches at the goal.
    pub goal: Vec<Contact>,
    /// The colliding stretches of the straight joint motion (empty when it
    /// is clear).
    pub straight: Vec<BlockedStretch>,
    /// The share of configurations within 0.2 rad (every joint) of the
    /// start that are free: low means the start is boxed in and a search
    /// struggles to leave it.
    pub free_near_start: f64,
    /// The same around the goal.
    pub free_near_goal: f64,
}

/// Configurations sampled near the start and goal, and how far (rad).
const NEAR_SAMPLES: usize = 200;
const NEAR_RAD: f64 = 0.2;
/// Below this share of free neighbours a start or goal counts as boxed in.
const CRAMPED: f64 = 0.2;

impl Diagnosis {
    /// Whether nothing was found against the problem: start and goal free
    /// and within limits, and the straight motion clear.
    #[must_use]
    pub fn is_clear(&self) -> bool {
        self.outside_limits.is_empty()
            && self.start.is_empty()
            && self.goal.is_empty()
            && self.straight.is_empty()
    }

    /// The diagnosis in sentences, most decisive first.
    #[must_use]
    pub fn summary(&self) -> String {
        let contacts = |c: &[Contact]| {
            let mut s = c
                .iter()
                .take(3)
                .map(|c| {
                    format!(
                        "{} into {} ({:.1} cm)",
                        c.link,
                        c.obstacle,
                        100.0 * c.depth_m
                    )
                })
                .collect::<Vec<_>>()
                .join(", ");
            if c.len() > 3 {
                s += &format!(" and {} more", c.len() - 3);
            }
            s
        };
        let mut out = Vec::new();
        for v in &self.outside_limits {
            out.push(format!(
                "The {} has {} at {:.3}, outside its limits {:.3}..{:.3}.",
                v.at, v.joint, v.value, v.lower, v.upper
            ));
        }
        if !self.start.is_empty() {
            out.push(format!("The start collides: {}.", contacts(&self.start)));
        }
        if !self.goal.is_empty() {
            out.push(format!("The goal collides: {}.", contacts(&self.goal)));
        }
        if !out.is_empty() {
            return out.join(" ");
        }
        for (what, share) in [
            ("start", self.free_near_start),
            ("goal", self.free_near_goal),
        ] {
            if share < CRAMPED {
                out.push(format!(
                    "The {what} is boxed in: {:.0}% of configurations within {NEAR_RAD} rad of it are free.",
                    100.0 * share
                ));
            }
        }
        if self.straight.is_empty() {
            out.insert(0, "The straight joint motion is clear.".into());
        } else {
            let stretches: Vec<String> = self
                .straight
                .iter()
                .map(|b| {
                    let (from, to) = ((100.0 * b.from).round(), (100.0 * b.to).round());
                    let at = if from == to {
                        format!("{from:.0}%")
                    } else {
                        format!("{from:.0}–{to:.0}%")
                    };
                    format!("{at} of the way, {}", contacts(&b.contacts))
                })
                .collect();
            out.insert(
                0,
                format!(
                    "The straight joint motion is blocked: {}.",
                    stretches.join("; ")
                ),
            );
        }
        out.join(" ")
    }
}

impl MotionProblem {
    /// What stands in the way of this problem (see [`Diagnosis`]), for
    /// when planning fails: it names the links and obstacles involved
    /// instead of only saying that no path was found. Static obstacles
    /// and self-collision only (not the forecast agents); 10–20 ms for
    /// the Panda in the benchmark's scenes, mostly the straight motion
    /// sampled every 0.005 rad and 400 configurations near start and goal.
    #[must_use]
    pub fn diagnose(&self) -> Diagnosis {
        let mut outside_limits = Vec::new();
        for (at, q) in [("start", &self.start_q), ("goal", &self.goal_q)] {
            for (j, &v) in self.chain.joints.iter().zip(q.iter()) {
                if v < j.lower || v > j.upper {
                    outside_limits.push(LimitViolation {
                        at: at.into(),
                        joint: j.name.clone(),
                        value: v,
                        lower: j.lower,
                        upper: j.upper,
                    });
                }
            }
        }
        let dof = self.chain.dof();
        let sized = self.start_q.len() == dof && self.goal_q.len() == dof;
        if !sized {
            return Diagnosis {
                outside_limits,
                start: Vec::new(),
                goal: Vec::new(),
                straight: Vec::new(),
                free_near_start: 0.0,
                free_near_goal: 0.0,
            };
        }
        let start = self.contacts(&self.start_q);
        let goal = self.contacts(&self.goal_q);
        Diagnosis {
            straight: self.blocked_stretches(),
            free_near_start: self.free_near(&self.start_q, 1),
            free_near_goal: self.free_near(&self.goal_q, 2),
            outside_limits,
            start,
            goal,
        }
    }

    /// What the arm touches at `q` (empty when it is free).
    #[must_use]
    pub fn contacts(&self, q: &[f64]) -> Vec<Contact> {
        if self.static_clearance(q) > 0.0 {
            return Vec::new();
        }
        let bodies = self.chain.named_bodies(q);
        let mut out = Vec::new();
        let (mut hulls, mut warm) = (HullClearance::default(), WarmStarts::default());
        let refine = !self.chain.hulls.is_empty() && !self.chain.capsules.is_empty();
        for (name, carrier, a, b, r) in &bodies {
            // the nearest obstacle by the capsule, unless the link's exact
            // geometry is clear of the whole scene
            let Some((obstacle, clear)) = self.nearest_obstacle(*a, *b, *r) else {
                continue;
            };
            if clear > 0.0 || (refine && hulls.of(self, q, *carrier, &mut warm) > 0.0) {
                continue;
            }
            push_deepest(&mut out, name, obstacle, -clear);
        }
        let gaps = self.chain.self_gaps(q);
        for (&(i, j), (gap, ..)) in self.chain.self_collision_pairs.iter().zip(gaps) {
            if gap <= 0.0 {
                // the exact verdict is contact; the capsules say how deep
                let (x, y) = (&bodies[i], &bodies[j]);
                let capsules = segment_distance(x.2, x.3, y.2, y.3) - x.4 - y.4;
                push_deepest(&mut out, &x.0, y.0.clone(), (-capsules).max(0.0));
            }
        }
        out.sort_by(|x, y| y.depth_m.total_cmp(&x.depth_m));
        out
    }

    /// The obstacle nearest to the capsule `a`-`b` of radius `r`, and its
    /// clearance (m), sampled along the axis.
    fn nearest_obstacle(&self, a: DVec3, b: DVec3, r: f64) -> Option<(String, f64)> {
        let n = (a.distance(b) / (0.25 * r.max(1e-3))).ceil().max(1.0) as usize;
        let points: Vec<DVec3> = (0..=n).map(|k| a.lerp(b, k as f64 / n as f64)).collect();
        let near = |d: &dyn Fn(DVec3) -> f64| {
            points
                .iter()
                .map(|&p| d(p) - r)
                .fold(f64::INFINITY, f64::min)
        };
        let boxes = self
            .scene
            .boxes
            .iter()
            .enumerate()
            .map(|(k, x)| (format!("box {k}"), near(&|p| x.distance(p))));
        let spheres = self.scene.spheres.iter().enumerate().map(|(k, s)| {
            (
                format!("sphere {k}"),
                near(&|p| s.center_m.distance(p) - s.radius_m),
            )
        });
        boxes.chain(spheres).min_by(|x, y| x.1.total_cmp(&y.1))
    }

    /// The colliding stretches of the straight joint motion, sampled every
    /// 0.005 rad and, where the samples miss it, at the samples' tightest
    /// point (the continuous check may still find the motion blocked
    /// between samples: then the stretch is that point).
    fn blocked_stretches(&self) -> Vec<BlockedStretch> {
        let (a, b) = (&self.start_q, &self.goal_q);
        let span = a
            .iter()
            .zip(b)
            .map(|(x, y)| (y - x).abs())
            .fold(0.0, f64::max);
        let n = (span / 0.005).ceil().max(1.0) as usize;
        let at = |u: f64| -> Vec<f64> { a.iter().zip(b).map(|(x, y)| x + (y - x) * u).collect() };
        let clear: Vec<f64> = (0..=n)
            .map(|k| self.static_clearance(&at(k as f64 / n as f64)))
            .collect();
        let mut out = Vec::new();
        let mut k = 0;
        while k <= n {
            if clear[k] > 0.0 {
                k += 1;
                continue;
            }
            let from = k;
            while k <= n && clear[k] <= 0.0 {
                k += 1;
            }
            let deepest = (from..k)
                .min_by(|&x, &y| clear[x].total_cmp(&clear[y]))
                .unwrap_or(from);
            out.push(BlockedStretch {
                from: from as f64 / n as f64,
                to: (k - 1) as f64 / n as f64,
                contacts: self.contacts(&at(deepest as f64 / n as f64)),
            });
        }
        if out.is_empty() && !self.segment_is_clear(a, b, 0.0, 0.1) {
            // between samples: name what is nearest at the tightest one
            let tight = (0..=n)
                .min_by(|&x, &y| clear[x].total_cmp(&clear[y]))
                .unwrap_or(0);
            let u = tight as f64 / n as f64;
            let q = at(u);
            let contacts = self
                .chain
                .named_bodies(&q)
                .iter()
                .filter_map(|(name, _, a, b, r)| {
                    self.nearest_obstacle(*a, *b, *r)
                        .map(|(o, c)| (name.clone(), o, c))
                })
                .min_by(|x, y| x.2.total_cmp(&y.2))
                .map(|(link, obstacle, c)| Contact {
                    link,
                    obstacle,
                    depth_m: (-c).max(0.0),
                })
                .into_iter()
                .collect();
            out.push(BlockedStretch {
                from: u,
                to: u,
                contacts,
            });
        }
        out
    }

    /// The share of configurations within [`NEAR_RAD`] of `q` (inside the
    /// limits) that are free.
    fn free_near(&self, q: &[f64], seed: u64) -> f64 {
        let mut rng = SplitMix64::new(0x6469_6167 ^ seed);
        let free = (0..NEAR_SAMPLES)
            .filter(|_| {
                let p: Vec<f64> = self
                    .chain
                    .joints
                    .iter()
                    .zip(q)
                    .map(|(j, &v)| {
                        rng.uniform(v - NEAR_RAD, v + NEAR_RAD)
                            .clamp(j.lower, j.upper)
                    })
                    .collect();
                self.static_clearance(&p) > 0.0
            })
            .count();
        free as f64 / NEAR_SAMPLES as f64
    }
}

/// Adds a contact, keeping one per link and obstacle (the deepest).
fn push_deepest(out: &mut Vec<Contact>, link: &str, obstacle: String, depth_m: f64) {
    if let Some(c) = out
        .iter_mut()
        .find(|c| c.link == link && c.obstacle == obstacle)
    {
        c.depth_m = c.depth_m.max(depth_m);
    } else {
        out.push(Contact {
            link: link.to_string(),
            obstacle,
            depth_m,
        });
    }
}
