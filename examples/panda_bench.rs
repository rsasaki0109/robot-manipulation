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

use robot_foresight::SplitMix64;
use robot_manipulation::tuning::{panda, panda_scenes, static_problem};
use robot_manipulation::{default_motion_pipeline, Aabb, MotionProblem, SerialChain};
use serde_json::{json, Value};

fn problem(
    arm: &Arc<SerialChain>,
    boxes: &[Aabb],
    start: Vec<f64>,
    goal: Vec<f64>,
) -> MotionProblem {
    static_problem(arm, boxes, start, goal)
}

/// The benchmark's scenes, or with `SCENES=thin` thin ones: a 6 mm
/// panel dividing the table, a 1 cm bar across it, and three 1 cm shelves
/// in front of the arm, which a check at samples along each motion can
/// step over. (The shelves are listed last, so the panel and bar queries
/// stay as they were.)
fn scenes() -> Vec<(&'static str, Vec<Aabb>)> {
    if std::env::var("SCENES").as_deref() != Ok("thin") {
        return panda_scenes();
    }
    let b = |min: [f64; 3], max: [f64; 3]| Aabb {
        min_m: min.into(),
        max_m: max.into(),
    };
    let table = b([0.3, -0.8, -0.05], [1.1, 0.8, 0.0]);
    vec![
        (
            "thin_panel",
            vec![table, b([0.25, -0.003, 0.0], [0.85, 0.003, 0.45])],
        ),
        (
            "thin_bar",
            vec![
                table,
                b([0.2, -0.6, 0.3], [0.8, 0.6, 0.31]),
                b([0.6, -0.005, 0.0], [0.61, 0.005, 0.3]),
            ],
        ),
        (
            "thin_shelves",
            std::iter::once(table)
                .chain(
                    [0.15, 0.4, 0.65]
                        .iter()
                        .map(|&z| b([0.35, -0.3, z - 0.005], [0.75, 0.3, z + 0.005])),
                )
                .collect(),
        ),
    ]
}

/// The scenes a query file names, from the file itself.
fn scenes_of(doc: &Value) -> Vec<(String, Vec<Aabb>)> {
    doc["scenes"]
        .as_array()
        .expect("scenes")
        .iter()
        .map(|s| {
            let boxes = s["boxes"]
                .as_array()
                .expect("boxes")
                .iter()
                .map(|b| Aabb {
                    min_m: glam::DVec3::from_slice(&floats(&b["min"])),
                    max_m: glam::DVec3::from_slice(&floats(&b["max"])),
                })
                .collect();
            (s["name"].as_str().expect("name").to_string(), boxes)
        })
        .collect()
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

/// `overrides`: `name=value` parameters of the `panda_planning` tuning
/// suite (the library defaults otherwise).
fn plan(input: &str, out: &str, overrides: &[String]) {
    use robot_manipulation::tuning::{panda_pipeline, Suite};
    let suite = Suite::PandaPlanning;
    let mut params = suite.defaults();
    for o in overrides {
        let (k, v) = o.split_once('=').expect("name=value");
        params.insert(k.to_string(), v.parse().expect("number"));
    }
    let params = suite.validate(&params).expect("valid parameters");
    let doc: Value =
        serde_json::from_str(&std::fs::read_to_string(input).expect("read")).expect("json");
    let arm = Arc::new(panda());
    let scenes = scenes_of(&doc);
    // `BENCH_SEED`: added to every query's seed, for further runs
    let base: u64 = std::env::var("BENCH_SEED").map_or(0, |s| s.parse().expect("number"));
    let mut results = Vec::new();
    for (i, q) in doc["queries"].as_array().unwrap().iter().enumerate() {
        if q.get("moveit_valid").and_then(Value::as_bool) == Some(false) {
            continue;
        }
        let name = q["scene"].as_str().unwrap();
        let boxes = &scenes.iter().find(|s| s.0 == name).unwrap().1;
        let p = problem(&arm, boxes, floats(&q["start"]), floats(&q["goal"]));
        let pipeline = if overrides.is_empty() {
            default_motion_pipeline(base + i as u64)
        } else {
            panda_pipeline(&params, base + i as u64)
        };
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
    let scenes = scenes_of(&doc);
    let mut rrt = RrtConnectProposer::default();
    if let Ok(n) = std::env::var("SHORTCUTS") {
        rrt.shortcut_iterations = n.parse().unwrap();
    }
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
        Some("plan") => plan(&args[2], &args[3], &args[4..]),
        Some("profile") => profile(&args[2]),
        Some("states") => states(&args[2], args.get(3).map_or(1000, |n| n.parse().unwrap())),
        _ => eprintln!(
            "usage: panda_bench queries OUT.json [N] | plan QUERIES.json OUT.json [name=value ...]"
        ),
    }
}
