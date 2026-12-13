//! A real arm from URDF: the Franka Emika Panda.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use glam::{DAffine3, DMat3, DVec3};
use std::sync::Arc;

use robot_foresight::{ForecastSet, ProposalContext, Proposer, SplitMix64};
use robot_manipulation::{
    default_motion_pipeline, DirectJointProposer, ManipScene, MotionProblem, SerialChain,
};

const PANDA: &str = include_str!("../assets/panda_arm.urdf");

fn panda(tip: &str) -> SerialChain {
    SerialChain::from_urdf(PANDA, "panda_link0", tip).expect("panda URDF")
}

/// Franka's published modified (Craig) DH parameters, an independent
/// description of the same arm: `T = Rx(alpha) Tx(a) Rz(q) Tz(d)`.
fn craig_flange(q: &[f64]) -> DAffine3 {
    let p = [
        (0.0, 0.0, 0.333),
        (-FRAC_PI_2, 0.0, 0.0),
        (FRAC_PI_2, 0.0, 0.316),
        (FRAC_PI_2, 0.0825, 0.0),
        (-FRAC_PI_2, -0.0825, 0.384),
        (FRAC_PI_2, 0.0, 0.0),
        (FRAC_PI_2, 0.088, 0.0),
    ];
    let mut t = DAffine3::IDENTITY;
    for ((alpha, a, d), qi) in p.iter().zip(q) {
        t = t
            * DAffine3::from_mat3(DMat3::from_rotation_x(*alpha))
            * DAffine3::from_translation(DVec3::new(*a, 0.0, 0.0))
            * DAffine3::from_mat3(DMat3::from_rotation_z(*qi))
            * DAffine3::from_translation(DVec3::new(0.0, 0.0, *d));
    }
    t * DAffine3::from_translation(DVec3::new(0.0, 0.0, 0.107))
}

fn random_q(arm: &SerialChain, rng: &mut SplitMix64) -> Vec<f64> {
    arm.joints
        .iter()
        .map(|j| rng.uniform(j.lower, j.upper))
        .collect()
}

#[test]
fn urdf_kinematics_match_the_published_dh_parameters() {
    let arm = panda("panda_link8");
    assert_eq!(arm.dof(), 7);
    let mut rng = SplitMix64::new(11);
    for _ in 0..200 {
        let q = random_q(&arm, &mut rng);
        let a = arm.end_effector(&q);
        let b = craig_flange(&q);
        assert!(a.translation.distance(b.translation) < 1e-12);
        assert!(a.matrix3.abs_diff_eq(b.matrix3, 1e-12));
    }
}

#[test]
fn the_ready_pose_puts_the_hand_where_franka_says() {
    let arm = panda("panda_hand_tcp");
    let ready = [
        0.0,
        -FRAC_PI_4,
        0.0,
        -3.0 * FRAC_PI_4,
        0.0,
        FRAC_PI_2,
        FRAC_PI_4,
    ];
    let tcp = arm.end_effector(&ready);
    // flange at (0.3069, 0, 0.5903), the TCP 0.1034 below it, pointing down
    assert!(
        tcp.translation.distance(DVec3::new(0.3069, 0.0, 0.4869)) < 1e-3,
        "{}",
        tcp.translation
    );
    assert!(tcp.matrix3.z_axis.distance(DVec3::NEG_Z) < 1e-5);
}

#[test]
fn seven_dof_pose_ik_and_limits() {
    let arm = panda("panda_hand_tcp");
    let mut rng = SplitMix64::new(5);
    let mut solved = 0;
    for _ in 0..100 {
        let q = random_q(&arm, &mut rng);
        let target = arm.end_effector(&q);
        let seed: Vec<f64> = q.iter().map(|v| v + rng.uniform(-0.3, 0.3)).collect();
        let ik = arm.solve_pose_ik(target, &seed, 300).unwrap();
        assert!(arm.within_limits(&ik.q));
        if ik.position_error_m < 1e-6 && ik.orientation_error_rad < 1e-6 {
            solved += 1;
        }
    }
    assert!(solved >= 90, "solved {solved}/100");
}

/// Elbow folded flat, so swinging the hand (joint 6) drives it through the
/// upper arm.
const FOLDED: [f64; 7] = [0.0, -0.3, 0.0, -2.9, 0.0, 0.0, FRAC_PI_4];

fn folded_swing(arm: SerialChain) -> MotionProblem {
    let mut goal = FOLDED;
    goal[5] = 2.5;
    MotionProblem {
        chain: Arc::new(arm),
        scene: Arc::new(ManipScene::default()),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_q: FOLDED.to_vec(),
        goal_q: goal.to_vec(),
        start_t_s: 0.0,
        risk_threshold: 0.01,
        max_duration_s: 10.0,
    }
}

#[test]
fn self_collision_pairs_skip_neighbours_and_always_touching_links() {
    let arm = panda("panda_hand_tcp").with_self_collision(2000, 7);
    assert!(!arm.self_collision_pairs.is_empty());
    for &(i, j) in &arm.self_collision_pairs {
        assert!(j >= i + 2, "adjacent pair ({i}, {j})");
    }
    // Shoulder column against the hand is checked; the zero-length link
    // between joints 2 and 3 (and so any pair with it) is not.
    assert!(arm.self_collision_pairs.contains(&(0, 6)));
    assert!(!arm
        .self_collision_pairs
        .iter()
        .any(|&(i, j)| i == 1 || j == 1));
    let ready = [
        0.0,
        -FRAC_PI_4,
        0.0,
        -3.0 * FRAC_PI_4,
        0.0,
        FRAC_PI_2,
        FRAC_PI_4,
    ];
    assert!(arm.self_clearance(&ready) > 0.05);
    // No pairs, no check.
    assert_eq!(
        panda("panda_hand_tcp").self_clearance(&ready),
        f64::INFINITY
    );
}

#[test]
fn the_planner_unfolds_the_elbow_instead_of_swinging_the_hand_through_it() {
    let arm = panda("panda_hand_tcp").with_self_collision(2000, 7);
    let p = folded_swing(arm.clone());
    // The straight joint-space swing passes through the upper arm ...
    let direct = DirectJointProposer::default()
        .propose(
            &folded_swing(panda("panda_hand_tcp")),
            &mut ProposalContext {
                rng: SplitMix64::new(0),
            },
        )
        .unwrap();
    let worst = (0..=100)
        .map(|k| {
            let q = direct[0]
                .q_at(direct[0].duration_s() * f64::from(k) / 100.0)
                .unwrap();
            arm.self_clearance(&q)
        })
        .fold(f64::INFINITY, f64::min);
    assert!(worst < 0.0, "direct swing clearance {worst}");
    // ... so with self-collision on, the pipeline picks a path around it.
    let d = default_motion_pipeline(4).decide(&p);
    let traj = &d
        .selected()
        .unwrap_or_else(|| panic!("{}", d.summary()))
        .candidate
        .solution;
    let t0 = traj.start_t_s();
    for k in 0..=400 {
        let q = traj
            .q_at(t0 + traj.duration_s() * f64::from(k) / 400.0)
            .unwrap();
        assert!(arm.self_clearance(&q) > 0.0, "self-collision at sample {k}");
    }
}
