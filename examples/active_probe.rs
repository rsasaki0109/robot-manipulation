//! Reactive against active grasping on many random bars.
//!
//! A bar is somewhere near where the camera says, turned a little, with its
//! weight off-centre by an unknown amount. Three policies get the same
//! belief and the same hidden bar:
//!
//! - **one-shot**: grasp where the belief says success is likeliest, once;
//! - **reactive**: the same, but learn from each failed grasp and retry;
//! - **active**: [`ObjectBelief::choose_action`] — touch and heft the bar
//!   until a grasp is likely enough, then grasp.
//!
//! `cargo run --release --example active_probe [EPISODES]`

use glam::DVec3;
use robot_foresight::SplitMix64;
use robot_manipulation::{
    action_reading, state_after, ActivePolicy, BarObject, GraspOutcome, ManipAction, ObjectBelief,
    ObjectState, ParallelGripper, Reading,
};

const BUDGET: usize = 12;

#[derive(Default)]
struct Tally {
    lifted: usize,
    failed: usize,
    probes: usize,
    actions: usize,
    first_try: usize,
}

fn normal(rng: &mut SplitMix64) -> f64 {
    let u = rng.next_f64().max(1e-300);
    (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * rng.next_f64()).cos()
}

fn main() {
    let episodes: u64 = std::env::args()
        .nth(1)
        .and_then(|a| a.parse().ok())
        .unwrap_or(200);
    let object = BarObject {
        size_m: DVec3::new(0.05, 0.26, 0.08),
        base_z_m: -0.22,
        mass_kg: 0.6,
    };
    let gripper = ParallelGripper::default();
    let estimate = ObjectState {
        x_m: 0.45,
        y_m: -0.22,
        yaw_rad: 0.0,
        com_m: 0.0,
    };
    let sigma = ObjectState {
        x_m: 0.022,
        y_m: 0.015,
        yaw_rad: 0.12,
        com_m: 0.06,
    };
    let policy = ActivePolicy::default();
    let mut rng = SplitMix64::new(2026);
    let mut tallies: [Tally; 3] = Default::default();
    for seed in 0..episodes {
        let truth = ObjectState {
            x_m: estimate.x_m + sigma.x_m * normal(&mut rng),
            y_m: estimate.y_m + sigma.y_m * normal(&mut rng),
            yaw_rad: sigma.yaw_rad * normal(&mut rng),
            com_m: (sigma.com_m * normal(&mut rng)).clamp(-0.12, 0.12),
        };
        for (k, tally) in tallies.iter_mut().enumerate() {
            let mut belief = ObjectBelief::gaussian(object, gripper, estimate, sigma, 400, seed);
            let mut state = truth;
            let budget = if k == 0 { 1 } else { BUDGET };
            let mut failed = 0;
            for _ in 0..budget {
                let action = if k == 2 {
                    belief
                        .choose_action(&ActivePolicy { seed, ..policy })
                        .action
                } else {
                    ManipAction::Grasp(belief.best_grasp(0.005).0)
                };
                let reading = action_reading(&object, &gripper, &state, &action);
                tally.actions += 1;
                if matches!(action, ManipAction::Grasp(_)) {
                    if matches!(reading, Reading::Grasped(GraspOutcome::Holds { .. })) {
                        tally.lifted += 1;
                        if failed == 0 {
                            tally.first_try += 1;
                        }
                        break;
                    }
                    failed += 1;
                } else {
                    tally.probes += 1;
                }
                belief.observe_action(
                    &action,
                    &reading,
                    policy.touch_sigma_m,
                    policy.torque_sigma_nm,
                );
                state = state_after(&state, &action, &reading);
            }
            tally.failed += failed;
        }
    }
    let n = episodes as f64;
    println!("{episodes} random bars, at most {BUDGET} actions each\n");
    println!(
        "{:<10} {:>8} {:>16} {:>14} {:>9} {:>9}",
        "policy", "lifted", "lifted 1st grasp", "failed grasps", "probes", "actions"
    );
    for (name, t) in ["one-shot", "reactive", "active"].iter().zip(&tallies) {
        println!(
            "{:<10} {:>7.1}% {:>15.1}% {:>14.2} {:>9.2} {:>9.2}",
            name,
            100.0 * t.lifted as f64 / n,
            100.0 * t.first_try as f64 / n,
            t.failed as f64 / n,
            t.probes as f64 / n,
            t.actions as f64 / n,
        );
    }
}
