//! Plans for any arm from its URDF alone (and the collision meshes it
//! names): no SRDF, no configuration files.
//!
//! ```sh
//! cargo run --release --example plan_urdf -- assets/panda_arm.urdf
//! cargo run --release --example plan_urdf -- my_robot.urdf --box 0.3,-0.1,0,0.5,0.1,0.6
//! cargo run --release --example plan_urdf -- humanoid.urdf --base torso_link --tip left_wrist_link
//! ```
//!
//! The arm's base and tip links are found in the URDF
//! (`SerialChain::urdf_arm_ends`; `--base` and `--tip` name them instead), its self-collision pairs are chosen the
//! way MoveIt's setup assistant builds an allowed-collision matrix
//! (`SerialChain::with_self_collision`), and 20 random queries are
//! planned around a box (scaled to the arm's reach unless `--box` gives
//! `min_x,min_y,min_z,max_x,max_y,max_z` in metres; repeatable). Failures
//! are explained (`MotionProblem::diagnose`).

use std::sync::Arc;
use std::time::Instant;

use glam::DVec3;
use robot_foresight::SplitMix64;
use robot_manipulation::tuning::static_problem;
use robot_manipulation::{default_motion_pipeline, Aabb, SerialChain};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(path) = args.first() else {
        eprintln!("usage: plan_urdf ROBOT.urdf [--base LINK] [--tip LINK] [--box min_x,min_y,min_z,max_x,max_y,max_z]...");
        std::process::exit(2);
    };
    let xml = std::fs::read_to_string(path).expect("read the URDF");
    let t = Instant::now();
    let named = |flag: &str| args.windows(2).find(|w| w[0] == flag).map(|w| w[1].clone());
    let (base, tip) = match (named("--base"), named("--tip")) {
        (Some(b), Some(t)) => (b, t),
        (b, t) => {
            let (fb, ft) = SerialChain::urdf_arm_ends(&xml).expect("an arm in the URDF");
            (b.unwrap_or(fb), t.unwrap_or(ft))
        }
    };
    let arm = SerialChain::from_urdf_file(std::path::Path::new(path), Some((&base, &tip)))
        .expect("a serial chain")
        .with_self_collision(1000, 1);
    let arm = Arc::new(arm);
    let load_ms = t.elapsed().as_secs_f64() * 1e3;
    let names: Vec<&str> = arm.joints.iter().map(|j| j.name.as_str()).collect();
    println!(
        "arm: {base} -> {tip}, {} joints ({})",
        arm.dof(),
        names.join(", ")
    );
    println!(
        "collision: {}; {} self-collision pairs; loaded in {load_ms:.0} ms",
        if arm.capsules.is_empty() {
            format!(
                "a {:.0} mm sphere chain along the links (collision geometry not read)",
                1000.0 * arm.link_radius_m
            )
        } else if arm.hulls.is_empty() {
            format!("{} capsules from the URDF's primitives", arm.capsules.len())
        } else {
            format!(
                "{} convex pieces of the collision meshes ({} vertices), each in a capsule",
                arm.hulls.len(),
                arm.hulls.iter().map(|h| h.vertices_m.len()).sum::<usize>()
            )
        },
        arm.self_collision_pairs.len()
    );

    let mut rng = SplitMix64::new(2026);
    let random = |rng: &mut SplitMix64| -> Vec<f64> {
        arm.joints
            .iter()
            .map(|j| rng.uniform(j.lower, j.upper))
            .collect()
    };
    let mut boxes: Vec<Aabb> = args
        .windows(2)
        .filter(|w| w[0] == "--box")
        .map(|w| {
            let v: Vec<f64> = w[1]
                .split(',')
                .map(|x| x.trim().parse().expect("a number"))
                .collect();
            assert_eq!(v.len(), 6, "--box takes six numbers");
            Aabb {
                min_m: DVec3::new(v[0], v[1], v[2]),
                max_m: DVec3::new(v[3], v[4], v[5]),
            }
        })
        .collect();
    if boxes.is_empty() {
        // a post in front of the arm, at half its reach
        let reach = (0..200)
            .map(|_| arm.end_effector(&random(&mut rng)).translation.length())
            .fold(0.0, f64::max);
        let (c, h) = (DVec3::new(0.5 * reach, 0.0, 0.3 * reach), 0.08 * reach);
        boxes.push(Aabb {
            min_m: c - DVec3::new(h, h, 0.3 * reach),
            max_m: c + DVec3::new(h, h, 0.3 * reach),
        });
        println!(
            "scene: a post at {:.2} m (half the arm's {reach:.2} m reach)",
            c.x
        );
    }
    let problem = |start: Vec<f64>, goal: Vec<f64>| static_problem(&arm, &boxes, start, goal);
    let free = |q: &[f64]| problem(q.to_vec(), q.to_vec()).static_clearance(q) > 0.0;
    let sample = |rng: &mut SplitMix64| {
        (0..100_000).map(|_| random(rng)).find(|q| free(q)).unwrap_or_else(|| {
            eprintln!("no collision-free configuration in 100 000 samples: pass --base/--tip or --box");
            std::process::exit(1)
        })
    };

    let (mut times, mut failed) = (Vec::new(), Vec::new());
    for i in 0..20 {
        let (start, goal) = (sample(&mut rng), sample(&mut rng));
        let p = problem(start, goal);
        let t = Instant::now();
        let d = default_motion_pipeline(i).decide(&p);
        let ms = t.elapsed().as_secs_f64() * 1e3;
        match d.selected() {
            Some(sel) => times.push((ms, sel.candidate.proposer.clone())),
            None => failed.push(p),
        }
    }
    times.sort_by(|a, b| a.0.total_cmp(&b.0));
    let around = times.iter().filter(|t| t.1 != "direct_joint").count();
    println!(
        "planned {}/20 random queries: median {:.1} ms, slowest {:.1} ms; {around} needed a way around",
        times.len(),
        times.get(times.len() / 2).map_or(0.0, |t| t.0),
        times.last().map_or(0.0, |t| t.0),
    );
    for p in &failed {
        println!("not solved: {}", p.diagnose().summary());
    }
}
