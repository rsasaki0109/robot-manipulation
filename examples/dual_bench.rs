//! Two-arm benchmark, run side by side with MoveIt 2 (see
//! `bench/moveit/README.md`, "Two arms").
//!
//! Two Pandas stand 0.9 m apart, facing the same way, over one table (as in
//! `examples/dual_arm.rs`).
//!
//! `cargo run --release --example dual_bench -- queries OUT.json [N]` writes
//! the cell and `N` random start/goal pairs for both arms. Each arm's own
//! straight motion is clear of the table, but the two arms would come
//! within the margin of each other if both moved straight at once.
//! `... -- plan QUERIES.json OUT.json` plans every query marked valid and
//! writes timing, success and the path's vertices (14 joints each: arm 0's
//! seven, then arm 1's). Each edge is straight in joint space.

use std::sync::Arc;
use std::time::Instant;

use glam::{DAffine3, DVec3};
use robot_foresight::SplitMix64;
use robot_manipulation::tuning::{panda, static_problem};
use robot_manipulation::{
    Aabb, DualArmPlanner, DualArmProblem, DualQ, JointRateLimits, SerialChain,
};
use serde_json::{json, Value};

/// Each arm's base, along y.
const BASES_Y: [f64; 2] = [-0.45, 0.45];
/// Closest gap (m) the arms keep between their collision capsules.
const ARM_MARGIN_M: f64 = 0.02;

fn table() -> Aabb {
    Aabb {
        min_m: DVec3::new(0.25, -1.0, -0.4),
        max_m: DVec3::new(1.0, 1.0, -0.02),
    }
}

fn arms() -> [Arc<SerialChain>; 2] {
    BASES_Y.map(|y| {
        let mut c = panda();
        c.base = DAffine3::from_translation(DVec3::new(0.0, y, 0.0));
        Arc::new(c)
    })
}

fn problem(arms: &[Arc<SerialChain>; 2], start: &DualQ, goal: &DualQ) -> DualArmProblem {
    let boxes = [table()];
    DualArmProblem {
        arms: [
            static_problem(&arms[0], &boxes, start[0].clone(), goal[0].clone()),
            static_problem(&arms[1], &boxes, start[1].clone(), goal[1].clone()),
        ],
        arm_margin_m: ARM_MARGIN_M,
    }
}

fn queries(out: &str, n: usize) {
    let arms = arms();
    let limits: Vec<(f64, f64)> = arms[0].joints.iter().map(|j| (j.lower, j.upper)).collect();
    let mut rng = SplitMix64::new(11);
    let random = |rng: &mut SplitMix64| -> Vec<f64> {
        limits.iter().map(|&(lo, hi)| rng.uniform(lo, hi)).collect()
    };
    let mut qs = Vec::new();
    while qs.len() < n {
        let start: DualQ = [random(&mut rng), random(&mut rng)];
        let goal: DualQ = [random(&mut rng), random(&mut rng)];
        let p = problem(&arms, &start, &goal);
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
        qs.push(json!({ "seed": qs.len(), "start": start, "goal": goal }));
    }
    let t = table();
    let doc = json!({
        "bases_y": BASES_Y,
        "arm_margin_m": ARM_MARGIN_M,
        "boxes": [{ "min": t.min_m.to_array(), "max": t.max_m.to_array() }],
        "queries": qs,
    });
    std::fs::write(out, serde_json::to_string_pretty(&doc).unwrap()).unwrap();
    println!("{n} queries written to {out}");
}

fn dual(v: &Value) -> DualQ {
    let arm = |k: usize| -> Vec<f64> {
        v[k].as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_f64().unwrap())
            .collect()
    };
    [arm(0), arm(1)]
}

fn plan(path: &str, out: &str) {
    let doc: Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    let arms = arms();
    let planner = DualArmPlanner::default();
    let limits = JointRateLimits::panda();
    // `BENCH_SEED`: added to every query's seed, for further runs
    let offset: u64 = std::env::var("BENCH_SEED").map_or(0, |s| s.parse().unwrap());
    let mut results = Vec::new();
    for (i, q) in doc["queries"].as_array().unwrap().iter().enumerate() {
        if !q["moveit_valid"].as_bool().unwrap_or(true) {
            continue;
        }
        let (start, goal) = (dual(&q["start"]), dual(&q["goal"]));
        let p = problem(&arms, &start, &goal);
        let mut rng = SplitMix64::new(q["seed"].as_u64().unwrap() + offset);
        // timed: planning and putting both arms on one clock
        let t = Instant::now();
        let r = planner.plan(&p, &mut rng);
        let timed = r
            .as_ref()
            .ok()
            .map(|path| path.timed([&limits, &limits], 0.01, 0.05));
        let dt = t.elapsed().as_secs_f64();
        results.push(match r {
            Ok(path) => {
                let wps: Vec<Vec<f64>> = path
                    .path
                    .iter()
                    .map(|[a, b]| [a.clone(), b.clone()].concat())
                    .collect();
                json!({
                    "index": i, "success": true, "time_s": dt, "proposer": path.proposer,
                    "length_rad": path.length_rad(),
                    "duration_s": timed.and_then(|(_, t)| t.last().copied()),
                    "waypoints": wps,
                })
            }
            Err(e) => json!({ "index": i, "success": false, "time_s": dt, "error": e.to_string() }),
        });
    }
    let ok = results.iter().filter(|r| r["success"] == true).count();
    println!("{ok}/{} planned", results.len());
    std::fs::write(
        out,
        serde_json::to_string(&json!({ "planner": "robot_manipulation", "results": results }))
            .unwrap(),
    )
    .unwrap();
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("queries") => queries(&args[1], args.get(2).map_or(100, |n| n.parse().unwrap())),
        Some("plan") => plan(&args[1], &args[2]),
        _ => eprintln!("usage: dual_bench queries OUT.json [N] | plan QUERIES.json OUT.json"),
    }
}
