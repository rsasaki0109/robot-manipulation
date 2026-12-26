//! `MotionProblem::diagnose`: what stands in the way, by name.

use std::sync::Arc;

use glam::DVec3;
use robot_manipulation::tuning::{panda, static_problem};
use robot_manipulation::Aabb;

const READY: [f64; 7] = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785];

fn around(p: DVec3, half: f64) -> Aabb {
    Aabb {
        min_m: p - DVec3::splat(half),
        max_m: p + DVec3::splat(half),
    }
}

#[test]
fn a_clear_problem_has_nothing_against_it() {
    let arm = Arc::new(panda());
    let mut goal = READY.to_vec();
    goal[0] = 0.5;
    let d = static_problem(&arm, &[], READY.to_vec(), goal).diagnose();
    assert!(d.is_clear(), "{d:?}");
    assert!(d
        .summary()
        .starts_with("The straight joint motion is clear"));
    assert!(d.free_near_start > 0.9 && d.free_near_goal > 0.9, "{d:?}");
}

#[test]
fn a_goal_in_a_box_names_the_gripper_and_the_box() {
    let arm = Arc::new(panda());
    let tip = arm.end_effector(&READY).translation;
    let boxes = [around(DVec3::new(0.0, 0.0, -1.0), 0.1), around(tip, 0.05)];
    let mut start = READY.to_vec();
    start[0] = 1.2;
    let d = static_problem(&arm, &boxes, start, READY.to_vec()).diagnose();
    assert!(d.start.is_empty(), "{d:?}");
    assert!(!d.goal.is_empty(), "{d:?}");
    assert!(d.goal.iter().all(|c| c.obstacle == "box 1"), "{d:?}");
    assert!(
        d.goal
            .iter()
            .any(|c| c.link.contains("hand") || c.link.contains("finger")),
        "{d:?}"
    );
    assert!(
        d.summary().starts_with("The goal collides: "),
        "{}",
        d.summary()
    );
}

#[test]
fn a_blocked_straight_motion_says_where_and_what() {
    let arm = Arc::new(panda());
    let tip = arm.end_effector(&READY).translation;
    // a thin panel standing across the gripper's swing
    let panel = Aabb {
        min_m: DVec3::new(0.2, -0.003, 0.0),
        max_m: DVec3::new(0.9, 0.003, tip.z + 0.3),
    };
    let (mut start, mut goal) = (READY.to_vec(), READY.to_vec());
    start[0] = 0.8;
    goal[0] = -0.8;
    let d = static_problem(&arm, &[panel], start, goal).diagnose();
    assert!(d.start.is_empty() && d.goal.is_empty(), "{d:?}");
    assert_eq!(d.straight.len(), 1, "{d:?}");
    let b = &d.straight[0];
    assert!(
        b.from > 0.1 && b.from < 0.5 && b.to > 0.5 && b.to < 1.0,
        "{b:?}"
    );
    assert!(b.contacts.iter().all(|c| c.obstacle == "box 0"), "{b:?}");
    assert!(
        d.summary()
            .starts_with("The straight joint motion is blocked: "),
        "{}",
        d.summary()
    );
}

#[test]
fn self_collision_and_limits_are_named() {
    let arm = Arc::new(panda());
    // the first of some random configurations where the arm meets itself
    let mut rng = robot_foresight::SplitMix64::new(1);
    let folded = std::iter::repeat_with(|| {
        arm.joints
            .iter()
            .map(|j| rng.uniform(j.lower, j.upper))
            .collect::<Vec<f64>>()
    })
    .take(200)
    .find(|q| static_problem(&arm, &[], q.clone(), q.clone()).static_clearance(q) <= 0.0)
    .expect("one meets itself");
    let d = static_problem(&arm, &[], READY.to_vec(), folded).diagnose();
    assert!(!d.goal.is_empty(), "{d:?}");
    assert!(
        d.goal
            .iter()
            .all(|c| c.obstacle.starts_with("panda_") && c.depth_m >= 0.0),
        "{d:?}"
    );
    let mut wild = READY.to_vec();
    wild[3] = 0.5; // the Panda's elbow only bends one way
    let d = static_problem(&arm, &[], READY.to_vec(), wild).diagnose();
    assert_eq!(d.outside_limits.len(), 1, "{d:?}");
    assert_eq!(d.outside_limits[0].at, "goal");
    assert!(
        d.summary().contains("outside its limits"),
        "{}",
        d.summary()
    );
}
