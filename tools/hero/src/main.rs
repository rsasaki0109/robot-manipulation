//! Renders the arm_shared_workspace trace with the Robot Native Engine wgpu
//! renderer: one PNG per frame and panel, plus `frames.json` with each
//! frame's time, for `hud.py` to label and encode.
//!
//! Every pose comes from the trace (the planners' output). The arm is drawn
//! as its collision model: 5 cm-radius cylinders between consecutive DH frame
//! origins. The hand is the forecast agent's 6 cm sphere.

use std::fs;
use std::path::{Path, PathBuf};

use rne_math::{Quat, Transform3, Vec3};
use rne_render::{Camera, PbrMaterial, RenderBackend, RenderScene, VisualShape};
use rne_render_wgpu::{CameraOrbit, WgpuRenderBackend};
use serde_json::Value;

const W: u32 = 480;
const H: u32 = 540;
/// Supersampling factor per axis.
const SS: u32 = 2;
const FPS: f64 = 25.0;
const HOLD_S: f64 = 1.6;
const FLOOR_Z: f64 = -0.80;
const LINK_R: f64 = 0.05;
const HAND_R: f64 = 0.06;
const YAW: f64 = 0.35;
/// Camera yaw sway amplitude (rad) over the loop.
const SWAY: f64 = 0.0;
const PITCH: f64 = 0.74;
const DIST: f64 = 2.7;
const CLEAR: [f32; 4] = [0.030, 0.036, 0.048, 1.0];

const CLASSICAL: [f32; 3] = [0.94, 0.42, 0.10];
const LEARNED: [f32; 3] = [0.15, 0.78, 0.33];
const HAND: [f32; 3] = [0.93, 0.18, 0.15];

/// The planner's frame is Z-up; RNE's is Y-up.
fn c(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[2], -p[1])
}

struct Frame {
    t: f64,
    hand: [f64; 3],
    arms: [Vec<([f64; 3], [f64; 3])>; 2],
}

fn parse(path: &Path) -> (Value, Vec<Frame>) {
    let text = fs::read_to_string(path).expect("read trace");
    let mut lines = text.lines().filter(|l| !l.trim().is_empty());
    let meta: Value = serde_json::from_str(lines.next().expect("meta")).expect("meta json");
    let v3 = |v: &Value, o: usize| [0, 1, 2].map(|i| v[o + i].as_f64().unwrap());
    let arm = |v: &Value| {
        v.as_array()
            .unwrap()
            .iter()
            .map(|f| (v3(f, 0), v3(f, 3)))
            .collect::<Vec<_>>()
    };
    let frames = lines
        .map(|l| {
            let v: Value = serde_json::from_str(l).expect("frame json");
            Frame {
                t: v["t"].as_f64().unwrap(),
                hand: v3(&v["hand"], 0),
                arms: [arm(&v["direct"]), arm(&v["selected"])],
            }
        })
        .collect();
    (meta, frames)
}

fn mat(rgb: [f32; 3], roughness: f32, metallic: f32, emissive: f32) -> PbrMaterial {
    PbrMaterial::new(
        [rgb[0], rgb[1], rgb[2], 1.0],
        roughness,
        metallic,
        [rgb[0] * emissive, rgb[1] * emissive, rgb[2] * emissive],
    )
}

fn push(scene: &mut RenderScene, shape: VisualShape, at: Transform3, m: PbrMaterial) {
    let mut item = RenderScene::item_from_visual(
        Default::default(),
        shape.clone(),
        m.base_color_rgba,
        Default::default(),
    );
    let mut t = at;
    let unit = item.transform.scale;
    t.scale = Vec3::new(t.scale.x * unit.x, t.scale.y * unit.y, t.scale.z * unit.z);
    item.transform = t;
    item.material = m;
    scene.items.push(item);
}

fn sphere(scene: &mut RenderScene, p: Vec3, r: f64, m: PbrMaterial) {
    push(
        scene,
        VisualShape::Sphere { radius_m: r },
        Transform3::from_translation_rotation(p, Quat::IDENTITY),
        m,
    );
}

/// A cylinder from `a` to `b` (RNE frame).
fn rod(scene: &mut RenderScene, a: Vec3, b: Vec3, r: f64, m: PbrMaterial) {
    let d = b - a;
    let len = d.length();
    if len < 1e-4 {
        return;
    }
    let rot = Quat::from_rotation_arc(Vec3::Z, d / len);
    push(
        scene,
        VisualShape::Cylinder {
            radius_m: r,
            length_m: len,
        },
        Transform3::from_translation_rotation((a + b) * 0.5, rot),
        m,
    );
}

fn boxy(scene: &mut RenderScene, centre: Vec3, size: Vec3, m: PbrMaterial) {
    push(
        scene,
        VisualShape::Box { size_m: size },
        Transform3::from_translation_rotation(centre, Quat::IDENTITY),
        m,
    );
}

fn stage(scene: &mut RenderScene) {
    let floor = FLOOR_Z;
    boxy(
        scene,
        c([0.3, 0.0, floor - 0.02]),
        Vec3::new(4.0, 0.04, 4.0),
        mat([0.075, 0.085, 0.10], 0.9, 0.0, 0.0),
    );
    let grid = mat([0.16, 0.18, 0.21], 0.8, 0.0, 0.25);
    for k in -8..=8 {
        let g = f64::from(k) * 0.25;
        boxy(
            scene,
            c([0.3 + g, 0.0, floor]),
            Vec3::new(0.006, 0.002, 4.0),
            grid.clone(),
        );
        boxy(
            scene,
            c([0.3, g, floor]),
            Vec3::new(4.0, 0.002, 0.006),
            grid.clone(),
        );
    }
    // The arm hangs below its base on some routes and never enters x < 0,
    // so it is mounted on a bracket from behind rather than a pedestal.
    let steel = mat([0.22, 0.24, 0.27], 0.45, 0.6, 0.0);
    rod(
        scene,
        c([-0.65, 0.0, floor]),
        c([-0.65, 0.0, 0.02]),
        0.07,
        steel.clone(),
    );
    rod(
        scene,
        c([-0.65, 0.0, floor]),
        c([-0.65, 0.0, floor + 0.03]),
        0.18,
        steel.clone(),
    );
    boxy(
        scene,
        c([-0.37, 0.0, -0.025]),
        Vec3::new(0.56, 0.05, 0.10),
        steel.clone(),
    );
    boxy(
        scene,
        c([-0.085, 0.0, 0.05]),
        Vec3::new(0.02, 0.20, 0.16),
        steel,
    );
    rod(
        scene,
        c([0.0, 0.0, -0.01]),
        c([0.0, 0.0, 0.10]),
        0.075,
        mat([0.13, 0.14, 0.16], 0.4, 0.5, 0.0),
    );
    boxy(
        scene,
        c([-0.045, 0.0, 0.045]),
        Vec3::new(0.07, 0.10, 0.11),
        mat([0.13, 0.14, 0.16], 0.4, 0.5, 0.0),
    );
}

fn arm(scene: &mut RenderScene, frames: &[([f64; 3], [f64; 3])], accent: [f32; 3]) {
    let shell = mat([0.86, 0.87, 0.89], 0.35, 0.05, 0.0);
    let dark = mat([0.13, 0.14, 0.16], 0.4, 0.5, 0.0);
    let accent_m = mat(accent, 0.35, 0.1, 0.35);
    for w in frames.windows(2) {
        rod(scene, c(w[0].0), c(w[1].0), LINK_R, shell.clone());
        sphere(scene, c(w[1].0), LINK_R, shell.clone());
    }
    // joint housings: joint i turns about frame i-1's z axis
    for (i, (p, z)) in frames.iter().take(6).enumerate() {
        let (p, z) = (c(*p), c(*z));
        let half = if i == 0 { 0.04 } else { 0.06 };
        rod(
            scene,
            p - z * half,
            p + z * half,
            LINK_R * 1.15,
            dark.clone(),
        );
        rod(
            scene,
            p - z * (half + 0.004),
            p - z * (half - 0.012),
            LINK_R * 1.18,
            accent_m.clone(),
        );
        rod(
            scene,
            p + z * (half - 0.012),
            p + z * (half + 0.004),
            LINK_R * 1.18,
            accent_m.clone(),
        );
    }
    // tool: flange and two fingers along the last z axis
    let (p, z) = (c(frames[6].0), c(frames[6].1));
    rod(scene, p, p + z * 0.03, 0.04, dark.clone());
    let side = z.any_orthonormal_vector();
    for s in [-1.0, 1.0] {
        let base = p + z * 0.03 + side * (0.022 * s);
        rod(scene, base, base + z * 0.055, 0.009, accent_m.clone());
    }
}

fn hand(scene: &mut RenderScene, at: [f64; 3]) {
    let skin = mat([0.86, 0.60, 0.48], 0.6, 0.0, 0.0);
    let sleeve = mat([0.18, 0.27, 0.45], 0.8, 0.0, 0.0);
    let h = c(at);
    sphere(scene, h, HAND_R, skin.clone());
    // The forearm reaches in from above and outside the arm's reach.
    let out = Vec3::new(at[0], 0.0, -at[1]).normalize_or_zero();
    let dir = (out * 0.55 + Vec3::Y * 0.83).normalize();
    let wrist = h + dir * (HAND_R * 0.9);
    let elbow = wrist + dir * 0.30;
    rod(scene, wrist, elbow, 0.035, skin.clone());
    rod(scene, elbow, elbow + dir * 0.6, 0.055, sleeve);
}

fn forecast(scene: &mut RenderScene, start: [f64; 3]) {
    let red = mat(HAND, 0.5, 0.0, 1.4);
    for k in 0..=16 {
        let p = [start[0], start[1], start[2] + 0.05 * f64::from(k)];
        sphere(scene, c(p), 0.007, red.clone());
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let trace = PathBuf::from(args.get(1).expect("usage: hero TRACE OUT_DIR"));
    let out = PathBuf::from(args.get(2).expect("usage: hero TRACE OUT_DIR"));
    let (meta, frames) = parse(&trace);
    fs::create_dir_all(&out).expect("output dir");

    let sim_end = frames.last().unwrap().t;
    let mut times: Vec<f64> = (0..)
        .map(|i| f64::from(i) / FPS)
        .take_while(|t| *t <= sim_end + 1e-9)
        .collect();
    times.extend(std::iter::repeat_n(sim_end, (HOLD_S * FPS) as usize));
    let at = |t: f64| &frames[((t / 0.02).round() as usize).min(frames.len() - 1)];

    let mut backend = WgpuRenderBackend::new().expect("initialize wgpu");
    eprintln!("adapter: {:?}", backend.adapter_info().name);
    let mut sun = backend.sun();
    sun.direction = [0.45, 1.0, 0.55];
    sun.shadow_focus = Some(([0.3, FLOOR_Z, 0.0], 2.0));
    backend.set_sun(sun);
    let camera = Camera::new(W * SS, H * SS, 0.62);

    let env = |k: &str, d: f64| {
        std::env::var(k)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(d)
    };
    let (yaw0, pitch, dist) = (
        env("HERO_YAW", YAW),
        env("HERO_PITCH", PITCH),
        env("HERO_DIST", DIST),
    );
    let only: Option<usize> = std::env::var("HERO_ONLY").ok().and_then(|v| v.parse().ok());
    let accents = [CLASSICAL, LEARNED];
    let n = times.len();
    for (k, t) in times.iter().enumerate() {
        if only.is_some_and(|o| o != k) {
            continue;
        }
        let f = at(*t);
        let phase = std::f64::consts::TAU * k as f64 / n as f64;
        let orbit = CameraOrbit {
            yaw_rad: yaw0 + SWAY * phase.sin(),
            pitch_rad: pitch,
            distance_m: dist,
            focus: c([0.40, -0.02, -0.10]),
        };
        for (panel, accent) in accents.iter().enumerate() {
            let mut scene = RenderScene::new();
            stage(&mut scene);
            forecast(&mut scene, frames[0].hand);
            hand(&mut scene, f.hand);
            arm(&mut scene, &f.arms[panel], *accent);
            let trail = mat(*accent, 0.5, 0.0, 1.2);
            let mut s = 0.0;
            while s <= *t + 1e-9 {
                sphere(&mut scene, c(at(s).arms[panel][6].0), 0.008, trail.clone());
                s += 0.02;
            }
            backend.reset_taa_history();
            let rgba = backend
                .render_scene_camera(&camera, &orbit.camera_transform(), &scene, CLEAR)
                .expect("render")
                .color
                .rgba8;
            write_png(
                &out.join(format!("f{k:03}-{panel}.png")),
                &downsample(&rgba),
            )
            .expect("write frame");
        }
        if k % 10 == 0 {
            eprintln!("frame {k}/{n}");
        }
    }
    let times_json: Vec<String> = times.iter().map(|t| format!("{t:.3}")).collect();
    fs::write(
        out.join("frames.json"),
        format!("{{\"meta\":{meta},\"times\":[{}]}}", times_json.join(",")),
    )
    .expect("write frames.json");
}

fn downsample(rgba: &[u8]) -> Vec<u8> {
    let (w, ss) = ((W * SS) as usize, SS as usize);
    let mut out = vec![0u8; (W * H * 4) as usize];
    for y in 0..H as usize {
        for x in 0..W as usize {
            for ch in 0..4 {
                let mut sum = 0u32;
                for dy in 0..ss {
                    for dx in 0..ss {
                        sum += u32::from(rgba[((y * ss + dy) * w + x * ss + dx) * 4 + ch]);
                    }
                }
                out[(y * W as usize + x) * 4 + ch] = (sum / (ss * ss) as u32) as u8;
            }
        }
    }
    out
}

fn write_png(path: &Path, rgba: &[u8]) -> std::io::Result<()> {
    let mut enc = png::Encoder::new(fs::File::create(path)?, W, H);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header()?
        .write_image_data(rgba)
        .map_err(std::io::Error::other)
}
