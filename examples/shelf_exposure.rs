//! Why MoveIt's paths go through shelf boards more on one arm than on
//! another (README, "Against MoveIt on these URDFs"): for a query file's
//! shelf scene and MoveIt's results on it,
//! - the spacing of OMPL's edge checks at MoveIt's default resolution
//!   (0.005 of the summed joint ranges, in summed joint motion),
//! - how many query ends are within 2 cm of a board,
//! - how many of MoveIt's paths come within 1 cm of one, and how much of
//!   their length is spent there (this crate's model).
//!
//! `cargo run --release --example shelf_exposure -- URDF|panda BASE TIP QUERIES.json RESULTS.json...`
//! (`panda` uses the built-in Panda; BASE and TIP are then ignored).
use std::path::Path;
use std::sync::Arc;

use glam::DVec3;
use robot_manipulation::tuning::{panda, static_problem};
use robot_manipulation::{Aabb, SerialChain};
use serde_json::Value;

fn floats(v: &Value) -> Vec<f64> {
    v.as_array()
        .unwrap()
        .iter()
        .map(|x| x.as_f64().unwrap())
        .collect()
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let mut arm = if a[1] == "panda" {
        panda()
    } else {
        SerialChain::from_urdf_file(Path::new(&a[1]), Some((&a[2], &a[3]))).expect("urdf")
    };
    arm.self_collision_pairs.clear();
    let arm = Arc::new(arm);
    let doc: Value = serde_json::from_str(&std::fs::read_to_string(&a[4]).unwrap()).unwrap();
    let scene = doc["scenes"]
        .as_array()
        .unwrap()
        .iter()
        .find(|s| s["name"].as_str().unwrap().contains("shelves"))
        .expect("a shelves scene");
    // the boards: thin boxes above the floor (not a table)
    let boards: Vec<Aabb> = scene["boxes"]
        .as_array()
        .unwrap()
        .iter()
        .map(|b| Aabb {
            min_m: DVec3::from_slice(&floats(&b["min"])),
            max_m: DVec3::from_slice(&floats(&b["max"])),
        })
        .filter(|b| b.max_m.z - b.min_m.z < 0.03 && b.min_m.z > 0.0)
        .collect();
    let clearance =
        |q: &[f64]| static_problem(&arm, &boards, q.to_vec(), q.to_vec()).static_clearance(q);
    let step = 0.005 * arm.joints.iter().map(|j| j.upper - j.lower).sum::<f64>();

    let (mut near_ends, mut ends) = (0, 0);
    for q in doc["queries"].as_array().unwrap() {
        if q["scene"] != scene["name"] {
            continue;
        }
        for end in ["start", "goal"] {
            ends += 1;
            if clearance(&floats(&q[end])) < 0.02 {
                near_ends += 1;
            }
        }
    }

    let (mut near, mut samples, mut paths, mut close) = (0, 0, 0, 0);
    for file in &a[5..] {
        let res: Value = serde_json::from_str(&std::fs::read_to_string(file).unwrap()).unwrap();
        for r in res["results"].as_array().unwrap() {
            if !r["success"].as_bool().unwrap() {
                continue;
            }
            let w: Vec<Vec<f64>> = serde_json::from_value(r["waypoints"].clone()).unwrap();
            paths += 1;
            let mut any = false;
            let at = |s: &[Vec<f64>], t: f64| -> Vec<f64> {
                s[0].iter()
                    .zip(&s[1])
                    .map(|(x, y)| x + (y - x) * t)
                    .collect()
            };
            for s in w.windows(2) {
                let d: f64 = s[0].iter().zip(&s[1]).map(|(x, y)| (x - y).abs()).sum();
                let n = (d / (step / 10.0)).ceil().max(1.0) as usize;
                for k in 0..n {
                    samples += 1;
                    if clearance(&at(s, k as f64 / n as f64)) < 0.01 {
                        near += 1;
                        any = true;
                    }
                }
            }
            close += any as usize;
        }
    }
    println!(
        "{} boards {:.1} mm thick; OMPL checks every {step:.3} rad",
        boards.len(),
        1000.0 * (boards[0].max_m.z - boards[0].min_m.z)
    );
    println!("query ends within 2 cm of a board: {near_ends}/{ends}");
    println!(
        "MoveIt's paths within 1 cm of a board: {close}/{paths}; share of their length there: {:.1}%",
        100.0 * near as f64 / samples as f64
    );
}
