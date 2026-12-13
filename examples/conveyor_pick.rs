//! Picking a box off a moving conveyor: stop-look-plan-move against
//! perceiving, re-planning and servoing at once (see `run_episode`).
//!
//! ```text
//! cargo run --release --example conveyor_pick            # 50 seeds, summary
//! cargo run --release --example conveyor_pick -- --seed 3 # one run, events
//! ```

use glam::DVec3;
use robot_manipulation::{run_episode, Architecture, Episode, ReactiveConfig, SerialChain};

fn config(chain: &SerialChain, seed: u64, wobble: f64) -> ReactiveConfig {
    ReactiveConfig::conveyor_demo(chain, wobble, seed)
}

const STOP_AND_GO: Architecture = Architecture::StopAndGo { look_s: 0.5 };
const STREAMING: Architecture = Architecture::Streaming {
    descend_sigma_m: 0.004,
};

fn describe(e: &Episode) -> String {
    match e.grasped_s {
        Some(t) => format!(
            "grasped at {t:.2} s after {} failed grasps",
            e.failures.len()
        ),
        None => format!("timed out after {} failed grasps", e.failures.len()),
    }
}

fn main() {
    let chain = SerialChain::six_dof_arm(DVec3::ZERO);
    let args: Vec<String> = std::env::args().collect();
    if let Some(i) = args.iter().position(|a| a == "--seed") {
        let seed: u64 = args[i + 1].parse().expect("--seed N");
        let cfg = config(&chain, seed, 0.15);
        for arch in [STOP_AND_GO, STREAMING] {
            let e = run_episode(&chain, &cfg, arch, seed);
            println!("{arch:?}: {}", describe(&e));
            let mut last = None;
            for s in &e.samples {
                if last != Some(s.phase) {
                    println!("  {:5.2} s  {:?}", s.t_s, s.phase);
                    last = Some(s.phase);
                }
            }
            for f in &e.failures {
                println!("  failure at {:.2} s: {:?}", f.t_s, f.outcome);
            }
        }
        return;
    }
    let seeds = 50;
    let archs = [
        (
            "stop-and-go, look 0.3 s",
            Architecture::StopAndGo { look_s: 0.3 },
        ),
        ("stop-and-go, look 0.5 s", STOP_AND_GO),
        (
            "stop-and-go, look 1.0 s",
            Architecture::StopAndGo { look_s: 1.0 },
        ),
        ("streaming", STREAMING),
    ];
    for wobble in [0.0, 0.15] {
        println!(
            "\n{seeds} seeds · belt 15 cm/s ± {:.0} % · camera 30 Hz, 60 ms latency",
            100.0 * wobble
        );
        for (name, arch) in archs {
            let mut times = Vec::new();
            let mut failures = 0;
            for seed in 0..seeds {
                let e = run_episode(&chain, &config(&chain, seed, wobble), arch, seed);
                failures += e.failures.len();
                if let Some(t) = e.grasped_s {
                    times.push(t);
                }
            }
            times.sort_by(f64::total_cmp);
            let pct = |p: f64| {
                if times.is_empty() {
                    f64::NAN
                } else {
                    times[((times.len() - 1) as f64 * p).round() as usize]
                }
            };
            println!(
                "  {name:24} grasped {:2}/{seeds}  median {:.2} s  p90 {:.2} s  failed grasps {failures}",
                times.len(),
                pct(0.5),
                pct(0.9),
            );
        }
    }
}
