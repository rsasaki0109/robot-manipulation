//! Panda planning benchmark, run side by side with MoveIt 2 (see
//! `bench/moveit/README.md`).
//!
//! `cargo run --release --example panda_bench -- queries OUT.json [N]` writes
//! the scenes and `N` random start/goal pairs per scene that are free in this
//! crate's collision model. `... -- plan QUERIES.json OUT.json` plans every
//! query marked valid and writes timing, success and waypoints.
//! `... -- states OUT.json [N]` writes `N` random configurations per scene
//! with this crate's collision verdict; `... -- profile QUERIES.json`
//! splits the time spent on queries the straight path cannot solve.

use std::sync::Arc;
use std::time::Instant;

use glam::DVec3;
use robot_foresight::{ForecastSet, SplitMix64};
use robot_manipulation::{default_motion_pipeline, Aabb, ManipScene, MotionProblem, SerialChain};
use serde_json::{json, Value};

const PANDA: &str = include_str!("../assets/panda_arm.urdf");
const SRDF: &str = include_str!("../assets/panda.srdf");

/// The Panda with the capsules that contain MoveIt's collision meshes and
/// MoveIt's self-collision exceptions.
fn panda() -> SerialChain {
    SerialChain::from_urdf(PANDA, "panda_link0", "panda_hand_tcp")
        .and_then(|arm| arm.with_srdf_self_collision(SRDF))
        .expect("panda URDF and SRDF")
}

fn aabb(min: [f64; 3], max: [f64; 3]) -> Aabb {
    Aabb {
        min_m: DVec3::from_array(min),
        max_m: DVec3::from_array(max),
    }
}

fn scenes() -> Vec<(&'static str, Vec<Aabb>)> {
    let table = aabb([0.3, -0.8, -0.05], [1.1, 0.8, 0.0]);
    let mut shelf = vec![
        aabb([0.55, -0.5, 0.0], [0.85, 0.5, 0.02]),
        aabb([0.55, -0.5, 0.36], [0.85, 0.5, 0.38]),
        aabb([0.55, -0.5, 0.72], [0.85, 0.5, 0.74]),
        aabb([0.83, -0.5, 0.0], [0.85, 0.5, 0.74]),
        aabb([0.55, -0.52, 0.0], [0.85, -0.5, 0.74]),
        aabb([0.55, 0.5, 0.0], [0.85, 0.52, 0.74]),
    ];
    shelf.push(table);
    vec![
        ("free", vec![]),
        (
            "table_post",
            vec![table, aabb([0.40, -0.06, 0.0], [0.52, 0.06, 0.9])],
        ),
        ("shelf", shelf),
    ]
}

fn problem(
    arm: &Arc<SerialChain>,
    boxes: &[Aabb],
    start: Vec<f64>,
    goal: Vec<f64>,
) -> MotionProblem {
    MotionProblem {
        chain: arm.clone(),
        scene: Arc::new(ManipScene {
            spheres: vec![],
            boxes: boxes.to_vec(),
        }),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_q: start,
        goal_q: goal,
        start_t_s: 0.0,
        risk_threshold: 0.01,
        max_duration_s: 60.0,
    }
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| x.as_f64().expect("number"))
        .collect()
}

fn queries(out: &str, n: usize) {
    let arm = Arc::new(panda());
    let mut rng = SplitMix64::new(2026);
    let mut scene_json = Vec::new();
    let mut qs = Vec::new();
    for (name, boxes) in scenes() {
        scene_json.push(json!({
            "name": name,
            "boxes": boxes.iter().map(|b| json!({
                "min": b.min_m.to_array(), "max": b.max_m.to_array()
            })).collect::<Vec<_>>(),
        }));
        let free =
            |q: &[f64]| problem(&arm, &boxes, q.to_vec(), q.to_vec()).static_clearance(q) > 0.0;
        let mut sample = || loop {
            let q: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            if free(&q) {
                return q;
            }
        };
        for _ in 0..n {
            let (start, goal) = (sample(), sample());
            qs.push(json!({ "scene": name, "start": start, "goal": goal }));
        }
    }
    let doc = json!({ "scenes": scene_json, "queries": qs });
    std::fs::write(out, serde_json::to_string_pretty(&doc).unwrap()).expect("write");
}

fn plan(input: &str, out: &str) {
    let doc: Value =
        serde_json::from_str(&std::fs::read_to_string(input).expect("read")).expect("json");
    let arm = Arc::new(panda());
    let scenes = scenes();
    let mut results = Vec::new();
    for (i, q) in doc["queries"].as_array().unwrap().iter().enumerate() {
        if q.get("moveit_valid").and_then(Value::as_bool) == Some(false) {
            continue;
        }
        let name = q["scene"].as_str().unwrap();
        let boxes = &scenes.iter().find(|s| s.0 == name).unwrap().1;
        let p = problem(&arm, boxes, floats(&q["start"]), floats(&q["goal"]));
        let pipeline = default_motion_pipeline(i as u64);
        let t = Instant::now();
        let d = pipeline.decide(&p);
        let time_s = t.elapsed().as_secs_f64();
        let sel = d.selected();
        if sel.is_none() {
            eprintln!("query {i} ({name}) failed:\n{}", d.summary());
        }
        results.push(json!({
            "index": i,
            "scene": name,
            "success": sel.is_some(),
            "time_s": time_s,
            "proposer": sel.map(|s| s.candidate.proposer.clone()),
            "duration_s": sel.map(|s| s.candidate.solution.duration_s()),
            "waypoints": sel.map(|s| s.candidate.solution.waypoints.iter().map(|w| w.q.clone()).collect::<Vec<_>>()),
        }));
    }
    std::fs::write(
        out,
        serde_json::to_string(&json!({ "results": results })).unwrap(),
    )
    .expect("write");
}

/// Random configurations per scene with this crate's verdict, to measure
/// how much free space the conservative capsules give up.
fn states(out: &str, n: usize) {
    let arm = Arc::new(panda());
    let mut rng = SplitMix64::new(7);
    let mut rows = Vec::new();
    for (name, boxes) in scenes() {
        for _ in 0..n {
            let q: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            let free = problem(&arm, &boxes, q.clone(), q.clone()).static_clearance(&q) > 0.0;
            rows.push(json!({ "scene": name, "q": q, "ours_free": free }));
        }
    }
    std::fs::write(
        out,
        serde_json::to_string(&json!({ "states": rows })).unwrap(),
    )
    .expect("write");
}

fn profile(input: &str) {
    use robot_foresight::{Certifier, ProposalContext, Proposer};
    use robot_manipulation::{
        time_scale_path, DirectJointProposer, MotionCertifier, RrtConnectProposer,
    };
    let doc: Value = serde_json::from_str(&std::fs::read_to_string(input).unwrap()).unwrap();
    let arm = Arc::new(panda());
    let scenes = scenes();
    let rrt = RrtConnectProposer::default();
    let (mut td, mut tg, mut ts, mut tc, mut nb, mut verts) = (0.0, 0.0, 0.0, 0.0, 0, 0);
    for (i, q) in doc["queries"].as_array().unwrap().iter().enumerate() {
        if q.get("moveit_valid").and_then(Value::as_bool) == Some(false) {
            continue;
        }
        let name = q["scene"].as_str().unwrap();
        let boxes = &scenes.iter().find(|s| s.0 == name).unwrap().1;
        let p = problem(&arm, boxes, floats(&q["start"]), floats(&q["goal"]));
        let mut ctx = ProposalContext {
            rng: SplitMix64::new(i as u64),
        };
        let t = Instant::now();
        let direct = DirectJointProposer::default().propose(&p, &mut ctx);
        let dt = t.elapsed().as_secs_f64();
        if direct.is_ok() {
            continue;
        }
        nb += 1;
        td += dt;
        let t = Instant::now();
        let Ok(path) = rrt.geometric_path(&p, &mut ctx.rng) else {
            continue;
        };
        tg += t.elapsed().as_secs_f64();
        verts += path.len();
        let t = Instant::now();
        let Ok(traj) = time_scale_path(&p, &path, &rrt.scaling) else {
            continue;
        };
        ts += t.elapsed().as_secs_f64();
        let t = Instant::now();
        let _ = MotionCertifier::default().certify(&p, &traj);
        tc += t.elapsed().as_secs_f64();
    }
    let ms = |x: f64| x * 1e3 / nb as f64;
    println!("{nb} blocked: direct {:.2} ms, rrt path {:.2} ms ({:.1} vertices), retime {:.2} ms, certify {:.2} ms", ms(td), ms(tg), verts as f64 / nb as f64, ms(ts), ms(tc));
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("queries") => queries(&args[2], args.get(3).map_or(100, |n| n.parse().unwrap())),
        Some("plan") => plan(&args[2], &args[3]),
        Some("profile") => profile(&args[2]),
        Some("states") => states(&args[2], args.get(3).map_or(1000, |n| n.parse().unwrap())),
        _ => eprintln!("usage: panda_bench queries OUT.json [N] | plan QUERIES.json OUT.json"),
    }
}
