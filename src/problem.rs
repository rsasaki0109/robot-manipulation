//! The motion problem handed to every motion stage.

use std::sync::Arc;

use robot_foresight::{ForecastSet, ForesightError, WorldForecast};

use crate::{ManipScene, SerialChain, Sphere};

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
        const MIN_SLACK_M: f64 = 1e-5;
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
        // the largest safe step from u, or None when u itself is too close
        let mut step_at = |u: f64, q: &mut Vec<f64>| -> Option<f64> {
            for ((qi, x), y) in q.iter_mut().zip(a).zip(b) {
                *qi = x + (y - x) * u;
            }
            self.chain
                .collision_spheres_with_carriers_into(q, &mut spheres, &mut on);
            let mut du = max_du;
            for (s, &c) in spheres.iter().zip(&on) {
                let slack = self.scene.clearance(s.center_m, s.radius_m) - margin_m;
                if slack.is_nan() || slack <= MIN_SLACK_M {
                    return None;
                }
                du = du.min(slack / rate[c]);
            }
            for (gap, c1, c2) in self.chain.self_gaps(q) {
                let slack = gap - 2.0 * margin_m;
                if slack.is_nan() || slack <= 2.0 * MIN_SLACK_M {
                    return None;
                }
                du = du.min(slack / pair_rate[c1.min(c2)][c1.max(c2)]);
            }
            Some(du)
        };
        // A blocked motion is usually blocked in the middle: look there
        // first (any point that collides decides the answer).
        for u in [0.5, 0.25, 0.75] {
            if step_at(u, &mut q).is_none() {
                return false;
            }
        }
        let mut u = 0.0;
        loop {
            let Some(du) = step_at(u, &mut q) else {
                return false;
            };
            if u >= 1.0 {
                return true;
            }
            u = (u + du).min(1.0);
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
        spheres
            .iter()
            .map(|s| self.scene.clearance(s.center_m, s.radius_m))
            .fold(self.chain.self_clearance(q), f64::min)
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
