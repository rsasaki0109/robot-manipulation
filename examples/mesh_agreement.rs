//! MoveIt's own Panda URDF, read with its collision meshes
//! (`SerialChain::from_urdf_file`), against the bundled Panda model (which
//! agrees with MoveIt on every one of 3000 configurations): the verdict on
//! 1000 random configurations per benchmark scene, and the planning time
//! on 100 queries per scene. Needs `moveit_resources_panda_description`
//! (ROS 2), or any URDF for the first line alone:
//!
//! ```sh
//! cargo run --release --example mesh_agreement -- \
//!   /opt/ros/jazzy/share/moveit_resources_panda_description/urdf/panda.urdf --agree
//! ```
use robot_foresight::SplitMix64;
use robot_manipulation::tuning::{panda, panda_scenes, static_problem};
use robot_manipulation::SerialChain;
use std::sync::Arc;
fn main() {
    let path = std::env::args().nth(1).unwrap();
    let t = std::time::Instant::now();
    let arm = SerialChain::from_urdf_file(std::path::Path::new(&path), None).unwrap();
    println!(
        "{} joints, {} capsules, {} hulls ({} verts) in {:.0} ms",
        arm.dof(),
        arm.capsules.len(),
        arm.hulls.len(),
        arm.hulls.iter().map(|h| h.vertices_m.len()).sum::<usize>(),
        t.elapsed().as_secs_f64() * 1e3
    );
    if std::env::args().nth(2).as_deref() != Some("--agree") {
        return;
    }
    let srdf = include_str!("../assets/panda.srdf");
    let mesh = Arc::new(arm.with_srdf_self_collision(srdf).unwrap());
    let bundled = Arc::new(panda());
    let mut rng = SplitMix64::new(9);
    for (name, boxes) in panda_scenes() {
        let (mut same, mut n, mut only_mesh, mut only_bundled) = (0, 0, 0, 0);
        for _ in 0..1000 {
            let q: Vec<f64> = bundled
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            let a = static_problem(&mesh, &boxes, q.clone(), q.clone()).static_clearance(&q) <= 0.0;
            let b =
                static_problem(&bundled, &boxes, q.clone(), q.clone()).static_clearance(&q) <= 0.0;
            n += 1;
            if a == b {
                same += 1
            } else if a {
                only_mesh += 1
            } else {
                only_bundled += 1
            }
        }
        println!("{name}: same verdict {same}/{n}; colliding only from meshes {only_mesh}, only bundled {only_bundled}");
    }
    // planning speed with each model, the same queries
    use robot_manipulation::{default_motion_pipeline, tuning::random_queries};
    for (name, boxes) in panda_scenes() {
        let qs = random_queries(&bundled, &boxes, 100, &mut SplitMix64::new(5));
        let mut row = Vec::new();
        for (label, arm) in [("bundled", &bundled), ("meshes", &mesh)] {
            let mut ms: Vec<f64> = Vec::new();
            let mut ok = 0;
            for (i, (a, b)) in qs.iter().enumerate() {
                let p = static_problem(arm, &boxes, a.clone(), b.clone());
                if p.static_clearance(a) <= 0.0 || p.static_clearance(b) <= 0.0 {
                    continue;
                }
                let t = std::time::Instant::now();
                ok += usize::from(
                    default_motion_pipeline(i as u64)
                        .decide(&p)
                        .selected()
                        .is_some(),
                );
                ms.push(t.elapsed().as_secs_f64() * 1e3);
            }
            ms.sort_by(f64::total_cmp);
            row.push(format!(
                "{label}: {ok}/{} median {:.2} ms p95 {:.1} ms",
                ms.len(),
                ms[ms.len() / 2],
                ms[ms.len() * 95 / 100]
            ));
        }
        println!("{name}: {}", row.join(" | "));
    }
}
