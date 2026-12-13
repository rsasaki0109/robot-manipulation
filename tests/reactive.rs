//! The conveyor pick: perceiving, re-planning and servoing at once against
//! stopping to look and plan.

use glam::DVec3;
use robot_manipulation::{run_episode, Architecture, Phase, ReactiveConfig, SerialChain};

const SEEDS: u64 = 12;
const STREAMING: Architecture = Architecture::Streaming {
    descend_sigma_m: 0.004,
};
const STOP_AND_GO: Architecture = Architecture::StopAndGo { look_s: 1.0 };

fn grasp_times(chain: &SerialChain, arch: Architecture, wobble: f64) -> (Vec<f64>, usize) {
    let mut times = Vec::new();
    let mut failures = 0;
    for seed in 0..SEEDS {
        let cfg = ReactiveConfig::conveyor_demo(chain, wobble, seed);
        let e = run_episode(chain, &cfg, arch, seed);
        failures += e.failures.len();
        times.extend(e.grasped_s);
    }
    times.sort_by(f64::total_cmp);
    (times, failures)
}

#[test]
fn the_baseline_works_on_a_steady_belt() {
    let chain = SerialChain::six_dof_arm(DVec3::ZERO);
    let (times, _) = grasp_times(&chain, STOP_AND_GO, 0.0);
    assert!(times.len() as u64 >= SEEDS - 1, "{times:?}");
}

#[test]
fn streaming_is_faster_and_shrugs_off_a_wobbling_belt() {
    let chain = SerialChain::six_dof_arm(DVec3::ZERO);
    for wobble in [0.0, 0.15] {
        let (fast, failures) = grasp_times(&chain, STREAMING, wobble);
        assert_eq!(fast.len() as u64, SEEDS, "wobble {wobble}");
        assert_eq!(failures, 0, "wobble {wobble}");
        let (slow, _) = grasp_times(&chain, STOP_AND_GO, wobble);
        let median = |t: &[f64]| t[t.len() / 2];
        assert!(median(&fast) < median(&slow), "{fast:?} vs {slow:?}");
    }
}

#[test]
fn a_grasped_object_rides_up_with_the_tool() {
    let chain = SerialChain::six_dof_arm(DVec3::ZERO);
    let cfg = ReactiveConfig::conveyor_demo(&chain, 0.15, 0);
    let e = run_episode(&chain, &cfg, STREAMING, 0);
    let last = e.samples.last().expect("samples");
    assert_eq!(last.phase, Phase::Done);
    let tool = chain.end_effector(&last.q).translation;
    assert!(last.object_m.z > cfg.conveyor.object.centre_z_m() + 0.05);
    assert!((last.object_m - tool).truncate().length() < 0.03);
}
