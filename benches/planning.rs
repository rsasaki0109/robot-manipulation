//! Planning-time benchmarks.
//!
//! ```bash
//! cargo bench --bench planning
//! ```
//!
//! - `shared_workspace`: the `arm_shared_workspace` example's swing past a
//!   resting hand (forecast-driven retiming dominates).
//! - `post`: a post blocks the direct sweep, so RRT-Connect searches.

use std::hint::black_box;
use std::sync::Arc;

use criterion::{criterion_group, criterion_main, Criterion};
use glam::DVec3;
use robot_foresight::Certifier;
use robot_foresight::{
    AgentForecast, FnModel, ForecastSet, ProposalContext, Proposer, SplitMix64, TimedState,
    TrajectoryMode,
};
use robot_manipulation::{
    default_grasp_pipeline, default_motion_pipeline, time_scale_path, Aabb, GraspProblem,
    LearnedViaPointProposer, ManipScene, MotionCertifier, MotionProblem, PointCloud,
    RrtConnectProposer, SerialChain, TimeScaling,
};

const START: [f64; 6] = [-0.8, -0.4, 0.8, 0.0, 0.0, 0.0];
const GOAL: [f64; 6] = [0.8, -0.4, 0.8, 0.0, 0.0, 0.0];

fn arm() -> Arc<SerialChain> {
    Arc::new(SerialChain::six_dof_arm(DVec3::ZERO))
}

fn mid_tip() -> DVec3 {
    let mut mid = START;
    mid[0] = 0.0;
    arm().end_effector(&mid).translation
}

fn hand(at: DVec3) -> ForecastSet {
    let still = |t_s| TimedState {
        t_s,
        position_m: at,
        velocity_mps: DVec3::ZERO,
    };
    ForecastSet {
        created_at_s: 0.0,
        horizon_s: 5.0,
        agents: vec![AgentForecast {
            agent_id: 1,
            radius_m: 0.06,
            half_height_m: 0.0,
            sigma0_m: 0.01,
            sigma_growth_mps: 0.0,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states: vec![
                    still(0.0),
                    still(2.0),
                    TimedState {
                        t_s: 2.5,
                        position_m: at + DVec3::Z * 0.8,
                        velocity_mps: DVec3::Z * 1.6,
                    },
                ],
            }],
        }],
    }
}

fn problem(scene: ManipScene, forecast: ForecastSet) -> MotionProblem {
    MotionProblem {
        chain: arm(),
        scene: Arc::new(scene),
        forecast: Arc::new(forecast),
        start_q: START.to_vec(),
        goal_q: GOAL.to_vec(),
        start_t_s: 0.0,
        risk_threshold: 0.01,
        max_duration_s: 10.0,
    }
}

fn shared_workspace() -> MotionProblem {
    problem(ManipScene::default(), hand(mid_tip()))
}

fn post() -> MotionProblem {
    let tip = mid_tip();
    problem(
        ManipScene {
            spheres: vec![],
            boxes: vec![Aabb {
                min_m: tip - DVec3::new(0.08, 0.08, 0.6),
                max_m: tip + DVec3::new(0.08, 0.08, 0.06),
            }],
        },
        ForecastSet::empty(0.0),
    )
}

fn motion_prior() -> FnModel<impl Fn(&[f32]) -> Vec<f32>> {
    FnModel::new("motion_prior_standin_v0", 15, 6, |x| {
        let mut via: Vec<f32> = (0..6).map(|i| 0.5 * (x[i] + x[6 + i])).collect();
        via[1] -= 1.0;
        via[2] -= 0.6;
        via
    })
}

fn kernels(c: &mut Criterion) {
    let p = shared_workspace();
    let q = START.to_vec();
    c.bench_function("kernel/collision_spheres", |b| {
        b.iter(|| p.chain.collision_spheres(black_box(&q)))
    });
    c.bench_function("kernel/risk", |b| b.iter(|| p.risk(black_box(&q), 1.0)));
}

fn shared(c: &mut Criterion) {
    let p = shared_workspace();
    let path = [START.to_vec(), GOAL.to_vec()];
    c.bench_function("shared_workspace/time_scale_path", |b| {
        b.iter(|| time_scale_path(&p, black_box(&path), &TimeScaling::default()).unwrap())
    });
    let traj = time_scale_path(&p, &path, &TimeScaling::default()).unwrap();
    c.bench_function("shared_workspace/certify", |b| {
        b.iter(|| MotionCertifier::default().certify(&p, black_box(&traj)))
    });
    let pipeline = default_motion_pipeline(166)
        .with_proposer(LearnedViaPointProposer::new(motion_prior(), 6).unwrap());
    c.bench_function("shared_workspace/motion_pipeline", |b| {
        b.iter(|| pipeline.decide(black_box(&p)))
    });
}

fn post_scene(c: &mut Criterion) {
    let p = post();
    let rrt = RrtConnectProposer::default();
    c.bench_function("post/rrt_connect_geometric", |b| {
        b.iter(|| rrt.geometric_path(&p, &mut SplitMix64::new(2)).unwrap())
    });
    let no_shortcut = RrtConnectProposer {
        shortcut_iterations: 0,
        ..RrtConnectProposer::default()
    };
    c.bench_function("post/rrt_connect_no_shortcut", |b| {
        b.iter(|| {
            no_shortcut
                .geometric_path(&p, &mut SplitMix64::new(2))
                .unwrap()
        })
    });
    c.bench_function("post/rrt_connect_proposer", |b| {
        b.iter(|| {
            rrt.propose(
                &p,
                &mut ProposalContext {
                    rng: SplitMix64::new(2),
                },
            )
            .unwrap()
        })
    });
    let pipeline = default_motion_pipeline(2);
    c.bench_function("post/motion_pipeline", |b| {
        b.iter(|| pipeline.decide(black_box(&p)))
    });
}

fn grasp(c: &mut Criterion) {
    let gp = GraspProblem {
        cloud: Arc::new(PointCloud::sample_box(
            DVec3::new(0.45, -0.35, 0.12),
            DVec3::new(0.05, 0.12, 0.08),
            0.01,
        )),
        chain: arm(),
        seed_q: START.to_vec(),
        max_width_m: 0.085,
        friction_coefficient: 0.4,
        pregrasp_offset_m: 0.1,
    };
    let pipeline = default_grasp_pipeline(166);
    c.bench_function("grasp/pipeline", |b| {
        b.iter(|| pipeline.decide(black_box(&gp)))
    });
}

criterion_group!(benches, kernels, shared, post_scene, grasp);
criterion_main!(benches);
