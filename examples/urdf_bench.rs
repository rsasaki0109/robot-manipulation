//! Planning benchmark for any URDF arm, run side by side with MoveIt 2
//! (see `bench/moveit/README.md`, "Any URDF").
//!
//! `cargo run --release --example urdf_bench -- queries ROBOT.urdf OUT.json [N] [--base LINK --tip LINK]`
//! writes the arm (its links, joints and the link pairs this crate checks
//! for self-collision, for MoveIt's SRDF), two scenes (free space, and a
//! post at half the arm's reach as in `plan_urdf`) and `N` random
//! start/goal pairs per scene free in this crate's collision model.
//! `... -- plan QUERIES.json OUT.json` plans every query marked valid and
//! writes timing, success and waypoints. Scenes: free space, a post at
//! half the reach, and three thin shelves in front of the arm. `... -- states QUERIES.json
//! OUT.json [N]` writes `N` random configurations per scene with this
//! crate's verdict (for `urdf_bench.py states` and `moveit-queries`).

use std::collections::BTreeSet;
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use glam::DVec3;
use robot_foresight::SplitMix64;
use robot_manipulation::tuning::static_problem;
use robot_manipulation::{default_motion_pipeline, Aabb, SerialChain};
use serde_json::{json, Value};

fn arm(urdf: &str, base: &str, tip: &str) -> SerialChain {
    SerialChain::from_urdf_file(Path::new(urdf), Some((base, tip)))
        .expect("a serial chain")
        .with_self_collision(1000, 1)
}

fn floats(v: &Value) -> Vec<f64> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|x| x.as_f64().expect("number"))
        .collect()
}

fn boxes_of(scene: &Value) -> Vec<Aabb> {
    scene["boxes"]
        .as_array()
        .expect("boxes")
        .iter()
        .map(|b| Aabb {
            min_m: DVec3::from_slice(&floats(&b["min"])),
            max_m: DVec3::from_slice(&floats(&b["max"])),
        })
        .collect()
}

fn queries(urdf: &str, out: &str, n: usize, base: Option<String>, tip: Option<String>) {
    let xml = std::fs::read_to_string(urdf).expect("read the URDF");
    let (base, tip) = match (base, tip) {
        (Some(b), Some(t)) => (b, t),
        (b, t) => {
            let (fb, ft) = SerialChain::urdf_arm_ends(&xml).expect("an arm in the URDF");
            (b.unwrap_or(fb), t.unwrap_or(ft))
        }
    };
    let arm = Arc::new(arm(urdf, &base, &tip));
    let mut rng = SplitMix64::new(2026);
    let random = |rng: &mut SplitMix64| -> Vec<f64> {
        arm.joints
            .iter()
            .map(|j| rng.uniform(j.lower, j.upper))
            .collect()
    };
    // a post in front of the arm, at half its reach (as plan_urdf)
    let reach = (0..200)
        .map(|_| arm.end_effector(&random(&mut rng)).translation.length())
        .fold(0.0, f64::max);
    let (c, h) = (DVec3::new(0.5 * reach, 0.0, 0.3 * reach), 0.08 * reach);
    let post = Aabb {
        min_m: c - DVec3::new(h, h, 0.3 * reach),
        max_m: c + DVec3::new(h, h, 0.3 * reach),
    };
    // three thin shelves in front of it (listed last: the free and post
    // queries stay as they were)
    let shelves: Vec<Aabb> = [0.1, 0.35, 0.6]
        .iter()
        .map(|&z| Aabb {
            min_m: DVec3::new(0.3 * reach, -0.35 * reach, (z - 0.01) * reach),
            max_m: DVec3::new(0.7 * reach, 0.35 * reach, (z + 0.01) * reach),
        })
        .collect();
    let mut scenes = Vec::new();
    let mut qs = Vec::new();
    for (name, boxes) in [("free", vec![]), ("post", vec![post]), ("shelves", shelves)] {
        scenes.push(json!({
            "name": name,
            "boxes": boxes.iter().map(|b: &Aabb| json!({
                "min": b.min_m.to_array(), "max": b.max_m.to_array()
            })).collect::<Vec<_>>(),
        }));
        let free = |q: &[f64]| {
            static_problem(&arm, &boxes, q.to_vec(), q.to_vec()).static_clearance(q) > 0.0
        };
        let mut sample = || loop {
            let q = random(&mut rng);
            if free(&q) {
                return q;
            }
        };
        for _ in 0..n {
            let (start, goal) = (sample(), sample());
            qs.push(json!({ "scene": name, "start": start, "goal": goal }));
        }
    }
    // the URDF link pairs this crate checks against each other
    let pairs: BTreeSet<(String, String)> = arm
        .self_collision_pairs
        .iter()
        .map(|&(i, j)| {
            let (a, b) = (&arm.capsules[i].link_name, &arm.capsules[j].link_name);
            if a < b {
                (a.clone(), b.clone())
            } else {
                (b.clone(), a.clone())
            }
        })
        .collect();
    let links: BTreeSet<&str> = arm.capsules.iter().map(|c| c.link_name.as_str()).collect();
    let doc = json!({
        "urdf": std::fs::canonicalize(urdf).expect("the URDF's path"),
        "base": base,
        "tip": tip,
        "reach_m": reach,
        "joints": arm.joints.iter().map(|j| j.name.clone()).collect::<Vec<_>>(),
        "links": links,
        "checked_pairs": pairs.iter().map(|(a, b)| [a, b]).collect::<Vec<_>>(),
        "scenes": scenes,
        "queries": qs,
    });
    std::fs::write(out, serde_json::to_string_pretty(&doc).unwrap()).expect("write");
    println!(
        "{base} -> {tip}: {} joints, {} link pairs checked; {} queries",
        arm.dof(),
        pairs.len(),
        doc["queries"].as_array().unwrap().len()
    );
}

fn plan(input: &str, out: &str) {
    let doc: Value =
        serde_json::from_str(&std::fs::read_to_string(input).expect("read")).expect("json");
    let t = Instant::now();
    let arm = Arc::new(arm(
        doc["urdf"].as_str().expect("urdf"),
        doc["base"].as_str().expect("base"),
        doc["tip"].as_str().expect("tip"),
    ));
    let load_s = t.elapsed().as_secs_f64();
    let base: u64 = std::env::var("BENCH_SEED").map_or(0, |s| s.parse().expect("number"));
    let scenes = doc["scenes"].as_array().expect("scenes");
    let mut results = Vec::new();
    for (i, q) in doc["queries"].as_array().unwrap().iter().enumerate() {
        if q.get("moveit_valid").and_then(Value::as_bool) == Some(false) {
            continue;
        }
        let name = q["scene"].as_str().unwrap();
        let scene = scenes.iter().find(|s| s["name"] == name).expect("scene");
        let p = static_problem(
            &arm,
            &boxes_of(scene),
            floats(&q["start"]),
            floats(&q["goal"]),
        );
        let t = Instant::now();
        let d = default_motion_pipeline(base + i as u64).decide(&p);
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
        serde_json::to_string(&json!({ "load_s": load_s, "results": results })).unwrap(),
    )
    .expect("write");
}

/// Random configurations per scene with this crate's verdict, beside the
/// queries file's arm and scenes, to measure how much free space the
/// fuller collision model gives up (and to sample queries free in MoveIt's
/// model instead).
fn states(input: &str, out: &str, n: usize) {
    let mut doc: Value =
        serde_json::from_str(&std::fs::read_to_string(input).expect("read")).expect("json");
    let arm = Arc::new(arm(
        doc["urdf"].as_str().expect("urdf"),
        doc["base"].as_str().expect("base"),
        doc["tip"].as_str().expect("tip"),
    ));
    let mut rng = SplitMix64::new(7);
    let mut rows = Vec::new();
    for scene in doc["scenes"].as_array().expect("scenes") {
        let boxes = boxes_of(scene);
        for _ in 0..n {
            let q: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            let free =
                static_problem(&arm, &boxes, q.clone(), q.clone()).static_clearance(&q) > 0.0;
            rows.push(json!({ "scene": scene["name"], "q": q, "ours_free": free }));
        }
    }
    let obj = doc.as_object_mut().expect("an object");
    obj.remove("queries");
    obj.insert("states".into(), Value::Array(rows));
    std::fs::write(out, serde_json::to_string(&doc).unwrap()).expect("write");
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let named = |flag: &str| args.windows(2).find(|w| w[0] == flag).map(|w| w[1].clone());
    match args.get(1).map(String::as_str) {
        Some("queries") => queries(
            &args[2],
            &args[3],
            args.get(4)
                .filter(|a| !a.starts_with("--"))
                .map_or(100, |n| n.parse().unwrap()),
            named("--base"),
            named("--tip"),
        ),
        Some("plan") => plan(&args[2], &args[3]),
        Some("states") => states(
            &args[2],
            &args[3],
            args.get(4).map_or(1000, |n| n.parse().unwrap()),
        ),
        _ => eprintln!(
            "usage: urdf_bench queries ROBOT.urdf OUT.json [N] [--base LINK --tip LINK] | plan QUERIES.json OUT.json | states QUERIES.json OUT.json [N]"
        ),
    }
}
