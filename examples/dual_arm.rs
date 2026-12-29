//! Two Pandas over one table, planned together.
//!
//! The arms stand 0.9 m apart, facing the same way. Random queries are
//! kept when each arm's own straight motion is clear of the table but the
//! two arms would touch if both moved straight at once: those need the
//! arms planned together. `DualArmPlanner` plans each one in the joined
//! space (14 joints), every edge checked along all of it against the table,
//! each arm itself and the other arm.
//!
//! ```bash
//! cargo run --release --example dual_arm
//! ```

use std::sync::Arc;
use std::time::Instant;

use glam::{DAffine3, DVec3};
use robot_foresight::SplitMix64;
use robot_manipulation::tuning::{panda, static_problem};
use robot_manipulation::{Aabb, DualArmPlanner, DualArmProblem, DualQ, SerialChain};

/// Closest gap (m) the arms keep between their collision capsules.
const ARM_MARGIN_M: f64 = 0.02;

fn arm_at(y: f64) -> Arc<SerialChain> {
    let mut c = panda();
    c.base = DAffine3::from_translation(DVec3::new(0.0, y, 0.0));
    Arc::new(c)
}

fn main() {
    let table = vec![Aabb {
        min_m: DVec3::new(0.25, -1.0, -0.4),
        max_m: DVec3::new(1.0, 1.0, -0.02),
    }];
    let arms = [arm_at(-0.45), arm_at(0.45)];
    let limits: Vec<(f64, f64)> = arms[0].joints.iter().map(|j| (j.lower, j.upper)).collect();
    let mut rng = SplitMix64::new(7);
    let random = |rng: &mut SplitMix64| -> Vec<f64> {
        limits.iter().map(|&(lo, hi)| rng.uniform(lo, hi)).collect()
    };
    let problem = |start: &DualQ, goal: &DualQ| DualArmProblem {
        arms: [
            static_problem(&arms[0], &table, start[0].clone(), goal[0].clone()),
            static_problem(&arms[1], &table, start[1].clone(), goal[1].clone()),
        ],
        arm_margin_m: ARM_MARGIN_M,
    };
    let planner = DualArmPlanner::default();
    let mut ms = Vec::new();
    while ms.len() < 50 {
        let start: DualQ = [random(&mut rng), random(&mut rng)];
        let goal: DualQ = [random(&mut rng), random(&mut rng)];
        let p = problem(&start, &goal);
        if !p.is_clear([&start[0], &start[1]], 0.0) || !p.is_clear([&goal[0], &goal[1]], 0.0) {
            continue;
        }
        let own = |i: usize| p.arms[i].segment_is_clear(&start[i], &goal[i], 0.0, 0.5);
        if !own(0)
            || !own(1)
            || p.arms_stay_apart([&start[0], &start[1]], [&goal[0], &goal[1]], 0.5)
        {
            continue;
        }
        let t = Instant::now();
        let plan = planner.plan(&p, &mut rng).expect("planned");
        ms.push(t.elapsed().as_secs_f64() * 1e3);
        assert_eq!(plan.proposer, "rrt_connect");
    }
    ms.sort_by(f64::total_cmp);
    println!(
        "{} queries where the arms would touch moving straight: planned in median {:.1} ms (max {:.1})",
        ms.len(),
        ms[ms.len() / 2],
        ms[ms.len() - 1]
    );
}
