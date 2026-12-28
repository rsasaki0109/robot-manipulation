//! The "Your robot" page (`web/site/urdf.html`): any arm from a URDF and
//! the collision meshes it names, dropped on the page, planned the same
//! way as the Panda.
//!
//! `urdf_load` takes the URDF text and the dropped files (base64, keyed by
//! the path they were dropped with), finds the arm in it unless told,
//! reads its meshes and samples its self-collision pairs; the chain is
//! kept for `urdf_fk`, `urdf_check`, `urdf_random` and `urdf_plan`.

use std::cell::RefCell;
use std::sync::Arc;

use glam::DVec3;
use robot_foresight::SplitMix64;
use robot_manipulation::tuning::static_problem;
use robot_manipulation::{Aabb, SerialChain};
use serde_json::{json, Value};

use super::{boxes, finite, frame_json, joints, transit, Res, DT};

thread_local! {
    static CHAIN: RefCell<Option<Arc<SerialChain>>> = const { RefCell::new(None) };
}

/// The bundled Panda (collision primitives), for a try without files.
const SAMPLE_URDF: &str = include_str!("../../assets/panda_arm.urdf");

/// Answers the page's `urdf_*` commands; `None` for any other.
pub(crate) fn handle(cmd: &str, req: &Value) -> Option<Res<Value>> {
    Some(match cmd {
        "urdf_sample" => Ok(json!({ "urdf": SAMPLE_URDF, "name": "panda_arm.urdf" })),
        "urdf_load" => load(req),
        "urdf_fk" => with_chain(|arm| {
            let q = joints(&req["q"], arm)?;
            Ok(json!({
                "links": arm.link_frames(&q).iter().map(frame_json).collect::<Vec<_>>(),
                "tool": arm.end_effector(&q).translation.to_array(),
            }))
        }),
        "urdf_check" => with_chain(|arm| {
            let q = joints(&req["q"], arm)?;
            let scene = boxes(&req["boxes"])?;
            let p = static_problem(arm, &scene, q.clone(), q.clone());
            let c = p.static_clearance(&q);
            let contacts = if c <= 0.0 { p.contacts(&q) } else { Vec::new() };
            Ok(json!({ "clearance": finite(c), "colliding": c <= 0.0, "contacts": contacts }))
        }),
        "urdf_random" => with_chain(|arm| {
            let scene = boxes(&req["boxes"])?;
            let mut rng = SplitMix64::new(req["seed"].as_u64().unwrap_or(1));
            free_configuration(arm, &scene, &mut rng)
                .map(|q| json!({ "q": q }))
                .ok_or_else(|| "no collision-free configuration in 20 000 samples".to_string())
        }),
        "urdf_plan" => with_chain(|arm| {
            let start = joints(&req["start"], arm)?;
            let goal = joints(&req["goal"], arm)?;
            let scene = boxes(&req["boxes"])?;
            let seed = req["seed"].as_u64().unwrap_or(1);
            let (q, info) = transit(arm, &scene, &start, &goal, seed)?;
            let tool: Vec<[f64; 3]> = q
                .iter()
                .map(|q| arm.end_effector(q).translation.to_array())
                .collect();
            Ok(json!({ "q": q, "tool_path": tool, "info": info, "dt": DT }))
        }),
        _ => return None,
    })
}

fn with_chain(f: impl FnOnce(&Arc<SerialChain>) -> Res<Value>) -> Res<Value> {
    let arm = CHAIN.with(|c| c.borrow().clone());
    match arm {
        Some(arm) => f(&arm),
        None => Err("no robot loaded".into()),
    }
}

fn free_configuration(
    arm: &Arc<SerialChain>,
    scene: &[Aabb],
    rng: &mut SplitMix64,
) -> Option<Vec<f64>> {
    (0..20_000)
        .map(|_| {
            arm.joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect::<Vec<f64>>()
        })
        .find(|q| static_problem(arm, scene, q.clone(), q.clone()).static_clearance(q) > 0.0)
}

/// The dropped file a mesh reference names: the one whose path shares the
/// longest tail of path components with it (so `package://pkg/meshes/a.stl`
/// finds `robot/meshes/a.stl`), compared without case.
fn find_file<'a>(files: &'a [(String, Vec<u8>)], reference: &str) -> Option<&'a [u8]> {
    let tail = reference
        .trim_start_matches("package://")
        .trim_start_matches("file://");
    let wanted: Vec<String> = tail
        .split(['/', '\\'])
        .filter(|s| !s.is_empty())
        .map(str::to_lowercase)
        .collect();
    files
        .iter()
        .map(|(path, bytes)| {
            let have: Vec<String> = path
                .split(['/', '\\'])
                .filter(|s| !s.is_empty())
                .map(str::to_lowercase)
                .collect();
            let shared = wanted
                .iter()
                .rev()
                .zip(have.iter().rev())
                .take_while(|(a, b)| a == b)
                .count();
            (shared, bytes)
        })
        .filter(|(shared, _)| *shared > 0)
        .max_by_key(|(shared, _)| *shared)
        .map(|(_, bytes)| bytes.as_slice())
}

fn load(req: &Value) -> Res<Value> {
    let xml = req["urdf"].as_str().ok_or("no URDF text")?;
    let mut files: Vec<(String, Vec<u8>)> = Vec::new();
    if let Some(map) = req["files"].as_object() {
        for (path, data) in map {
            let text = data.as_str().ok_or("a file that is not base64 text")?;
            files.push((
                path.clone(),
                base64(text).ok_or_else(|| format!("{path}: not base64"))?,
            ));
        }
    }
    let (found_base, found_tip) = SerialChain::urdf_arm_ends(xml).map_err(|e| e.to_string())?;
    let base = req["base"]
        .as_str()
        .filter(|s| !s.is_empty())
        .map_or(found_base, str::to_owned);
    let tip = req["tip"]
        .as_str()
        .filter(|s| !s.is_empty())
        .map_or(found_tip, str::to_owned);
    // which mesh references were asked for and not found
    let missing = RefCell::new(Vec::<String>::new());
    let loader = |reference: &str| {
        let found = find_file(&files, reference).map(<[u8]>::to_vec);
        if found.is_none() {
            missing.borrow_mut().push(reference.to_owned());
        }
        found
    };
    let chain = SerialChain::from_urdf_with_meshes(xml, &base, &tip, &loader)
        .map_err(|e| e.to_string())?
        .with_self_collision(1000, 1);
    let arm = Arc::new(chain);

    let mut rng = SplitMix64::new(7);
    let reach = (0..300)
        .map(|_| {
            let q: Vec<f64> = arm
                .joints
                .iter()
                .map(|j| rng.uniform(j.lower, j.upper))
                .collect();
            arm.end_effector(&q).translation.length()
        })
        .fold(0.0, f64::max);
    let model = if !arm.hulls.is_empty() {
        format!(
            "{} convex pieces of its collision meshes ({} vertices)",
            arm.hulls.len(),
            arm.hulls.iter().map(|h| h.vertices_m.len()).sum::<usize>()
        )
    } else if !arm.capsules.is_empty() {
        format!(
            "{} capsules from its collision primitives",
            arm.capsules.len()
        )
    } else {
        format!(
            "a {:.0} mm sphere chain along the links (collision geometry not read)",
            1000.0 * arm.link_radius_m
        )
    };
    let hulls: Vec<Value> = arm
        .hulls
        .iter()
        .map(|h| {
            json!({
                "link": h.link,
                "vertices": h.vertices_m.iter().flat_map(|v| v.to_array()).collect::<Vec<_>>(),
                "faces": h.faces.iter().flatten().collect::<Vec<_>>(),
            })
        })
        .collect();
    let capsules: Vec<Value> = arm
        .capsules
        .iter()
        .map(|c| json!({ "link": c.link, "a": c.a_m.to_array(), "b": c.b_m.to_array(), "r": c.radius_m }))
        .collect();
    let mid: Vec<f64> = arm
        .joints
        .iter()
        .map(|j| 0.5 * (j.lower + j.upper))
        .collect();
    let mut missing = missing.into_inner();
    missing.sort();
    missing.dedup();
    let reply = json!({
        "base": base,
        "tip": tip,
        "joints": arm.joints.iter().map(|j| json!({ "name": j.name, "lower": j.lower, "upper": j.upper })).collect::<Vec<_>>(),
        "model": model,
        "pairs": arm.self_collision_pairs.len(),
        "hulls": hulls,
        "capsules": capsules,
        "link_radius": arm.link_radius_m,
        "reach": reach,
        "mid": mid,
        "missing": missing,
        // a post in front of the arm at half its reach, as `plan_urdf` sets
        "post": post(reach),
        // three thin shelves in front of it, as `urdf_bench` sets
        "shelves": shelves(reach),
    });
    CHAIN.with(|c| *c.borrow_mut() = Some(arm));
    Ok(reply)
}

fn post(reach: f64) -> Value {
    let (c, h) = (DVec3::new(0.5 * reach, 0.0, 0.3 * reach), 0.08 * reach);
    let half = DVec3::new(h, h, 0.3 * reach);
    json!({ "min": (c - half).to_array(), "max": (c + half).to_array() })
}

fn shelves(reach: f64) -> Value {
    [0.1, 0.35, 0.6]
        .iter()
        .map(|&z| {
            json!({
                "min": [0.3 * reach, -0.35 * reach, (z - 0.01) * reach],
                "max": [0.7 * reach, 0.35 * reach, (z + 0.01) * reach],
            })
        })
        .collect()
}

/// Standard base64 (with or without padding; whitespace ignored).
fn base64(text: &str) -> Option<Vec<u8>> {
    let value = |c: u8| -> Option<u32> {
        Some(match c {
            b'A'..=b'Z' => c - b'A',
            b'a'..=b'z' => c - b'a' + 26,
            b'0'..=b'9' => c - b'0' + 52,
            b'+' => 62,
            b'/' => 63,
            _ => return None,
        } as u32)
    };
    let digits: Vec<u8> = text
        .bytes()
        .filter(|c| !c.is_ascii_whitespace() && *c != b'=')
        .collect();
    let mut out = Vec::with_capacity(digits.len() * 3 / 4);
    for chunk in digits.chunks(4) {
        let mut n = 0u32;
        for (k, &c) in chunk.iter().enumerate() {
            n |= value(c)? << (18 - 6 * k);
        }
        let bytes = n.to_be_bytes();
        out.extend_from_slice(&bytes[1..chunk.len()]);
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn b64(bytes: &[u8]) -> String {
        const T: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
        let mut s = String::new();
        for c in bytes.chunks(3) {
            let n = (u32::from(c[0]) << 16)
                | (u32::from(*c.get(1).unwrap_or(&0)) << 8)
                | u32::from(*c.get(2).unwrap_or(&0));
            for k in 0..4 {
                s.push(if k <= c.len() {
                    T[(n >> (18 - 6 * k) & 63) as usize] as char
                } else {
                    '='
                });
            }
        }
        s
    }

    #[test]
    fn base64_round_trips() {
        for n in 0..10 {
            let bytes: Vec<u8> = (0..n).map(|i| (i * 37 + 11) as u8).collect();
            assert_eq!(base64(&b64(&bytes)).unwrap(), bytes);
        }
        assert!(base64("a!b=").is_none());
    }

    #[test]
    fn mesh_references_find_dropped_files() {
        let files = vec![
            ("robot/meshes/base.STL".to_string(), vec![1]),
            ("robot/meshes/visual/base.stl".to_string(), vec![2]),
            ("robot/collision/link1.stl".to_string(), vec![3]),
        ];
        assert_eq!(
            find_file(&files, "package://robot/meshes/base.stl"),
            Some(&[1][..])
        );
        assert_eq!(
            find_file(&files, "package://x/collision/link1.stl"),
            Some(&[3][..])
        );
        assert_eq!(find_file(&files, "meshes/other.stl"), None);
    }

    fn call(req: Value) -> Value {
        serde_json::from_str(&crate::handle(&req.to_string())).unwrap()
    }

    #[test]
    fn the_sample_loads_and_plans() {
        let sample = call(json!({ "cmd": "urdf_sample" }));
        let r = call(json!({ "cmd": "urdf_load", "urdf": sample["urdf"] }));
        assert!(r["error"].is_null(), "{r}");
        assert_eq!(r["joints"].as_array().unwrap().len(), 7);
        let scene = json!([r["post"]]);
        let a = call(json!({ "cmd": "urdf_random", "boxes": scene, "seed": 3 }));
        let b = call(json!({ "cmd": "urdf_random", "boxes": scene, "seed": 4 }));
        let p =
            call(json!({ "cmd": "urdf_plan", "start": a["q"], "goal": b["q"], "boxes": scene }));
        assert!(p["error"].is_null(), "{p}");
        let q = p["q"].as_array().unwrap();
        assert_eq!(q.last().unwrap(), &b["q"]);
        let c = call(json!({ "cmd": "urdf_check", "q": b["q"], "boxes": scene }));
        assert_eq!(c["colliding"], false);
    }

    #[test]
    fn the_sample_plans_among_the_shelves() {
        let sample = call(json!({ "cmd": "urdf_sample" }));
        let r = call(json!({ "cmd": "urdf_load", "urdf": sample["urdf"] }));
        let scene = &r["shelves"];
        assert_eq!(scene.as_array().unwrap().len(), 3);
        for seed in 0..3 {
            let a = call(json!({ "cmd": "urdf_random", "boxes": scene, "seed": 10 + 2 * seed }));
            let b = call(json!({ "cmd": "urdf_random", "boxes": scene, "seed": 11 + 2 * seed }));
            let p = call(
                json!({ "cmd": "urdf_plan", "start": a["q"], "goal": b["q"], "boxes": scene }),
            );
            assert!(p["error"].is_null(), "{p}");
            for q in p["q"].as_array().unwrap() {
                let c = call(json!({ "cmd": "urdf_check", "q": q, "boxes": scene }));
                assert_eq!(c["colliding"], false);
            }
        }
    }

    #[test]
    fn a_dropped_mesh_is_read_and_a_missing_one_named() {
        let urdf = r#"<robot name="m">
          <link name="base"/>
          <link name="l1"><collision><origin xyz="0 0 0.2"/>
            <geometry><mesh filename="package://m/meshes/block.obj" scale="0.05 0.05 0.2"/></geometry>
          </collision></link>
          <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
            <axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="1"/></joint>
          <link name="l2"><collision>
            <geometry><mesh filename="package://m/meshes/gone.stl"/></geometry>
          </collision></link>
          <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
            <origin xyz="0 0 0.4"/><axis xyz="0 1 0"/><limit lower="-2" upper="2" velocity="1"/></joint>
        </robot>"#;
        let mut obj = String::new();
        for i in 0..8 {
            obj += &format!(
                "v {} {} {}\n",
                (i & 1) * 2 - 1,
                (i >> 1 & 1) * 2 - 1,
                (i >> 2 & 1) * 2 - 1
            );
        }
        let r = call(json!({ "cmd": "urdf_load", "urdf": urdf,
                             "files": { "m/meshes/block.obj": b64(obj.as_bytes()) } }));
        assert!(r["error"].is_null(), "{r}");
        assert_eq!(r["missing"], json!(["package://m/meshes/gone.stl"]));
        let r = call(json!({ "cmd": "urdf_load", "urdf": urdf.replace(
            r#"<link name="l2"><collision>
            <geometry><mesh filename="package://m/meshes/gone.stl"/></geometry>
          </collision></link>"#, r#"<link name="l2"/>"#),
            "files": { "m/meshes/block.obj": b64(obj.as_bytes()) } }));
        assert_eq!(r["hulls"].as_array().unwrap().len(), 1, "{r}");
        assert_eq!(r["missing"], json!([]));
    }
}
