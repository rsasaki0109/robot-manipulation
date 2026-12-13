//! 3D scene pieces, in the planner's Z-up frame converted to RNE's Y-up.

use rne_math::{Quat, Transform3, Vec3};
use rne_render::{PbrMaterial, RenderScene, VisualShape};

pub(crate) const FLOOR_Z: f64 = -0.80;
pub(crate) const LINK_R: f64 = 0.05;
pub(crate) const HAND_R: f64 = 0.06;

pub(crate) const CLASSICAL: [f32; 3] = [0.94, 0.42, 0.10];
pub(crate) const LEARNED: [f32; 3] = [0.15, 0.78, 0.33];
pub(crate) const HAND: [f32; 3] = [0.93, 0.18, 0.15];
pub(crate) const BLUE: [f32; 3] = [0.20, 0.55, 0.95];

/// The planner's frame is Z-up; RNE's is Y-up.
pub(crate) fn c(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[2], -p[1])
}

/// Origin and joint (z) axis of every DH frame, base first.
pub(crate) type ArmPose = Vec<([f64; 3], [f64; 3])>;

pub(crate) fn mat(rgb: [f32; 3], roughness: f32, metallic: f32, emissive: f32) -> PbrMaterial {
    PbrMaterial::new(
        [rgb[0], rgb[1], rgb[2], 1.0],
        roughness,
        metallic,
        [rgb[0] * emissive, rgb[1] * emissive, rgb[2] * emissive],
    )
}

pub(crate) fn push(scene: &mut RenderScene, shape: VisualShape, at: Transform3, m: PbrMaterial) {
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

pub(crate) fn sphere(scene: &mut RenderScene, p: Vec3, r: f64, m: PbrMaterial) {
    push(
        scene,
        VisualShape::Sphere { radius_m: r },
        Transform3::from_translation_rotation(p, Quat::IDENTITY),
        m,
    );
}

/// A cylinder from `a` to `b` (RNE frame).
pub(crate) fn rod(scene: &mut RenderScene, a: Vec3, b: Vec3, r: f64, m: PbrMaterial) {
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

pub(crate) fn boxy(scene: &mut RenderScene, centre: Vec3, size: Vec3, m: PbrMaterial) {
    push(
        scene,
        VisualShape::Box { size_m: size },
        Transform3::from_translation_rotation(centre, Quat::IDENTITY),
        m,
    );
}

pub(crate) fn stage(scene: &mut RenderScene) {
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

/// A static obstacle box given by its Z-up corners.
pub(crate) fn obstacle(scene: &mut RenderScene, min: [f64; 3], max: [f64; 3], rgb: [f32; 3]) {
    let centre = [0, 1, 2].map(|i| 0.5 * (min[i] + max[i]));
    let size = [0, 1, 2].map(|i| max[i] - min[i]);
    boxy(
        scene,
        c(centre),
        Vec3::new(size[0], size[2], size[1]),
        mat(rgb, 0.55, 0.1, 0.0),
    );
}

/// The arm drawn as its collision model; the last link (frame 5 to the
/// tool point, frame 6) is drawn as a two-finger gripper whose fingertips
/// meet at the tool point, `opening_m` apart along `side` (any axis
/// perpendicular to the last link when `None`).
pub(crate) fn arm(
    scene: &mut RenderScene,
    frames: &[([f64; 3], [f64; 3])],
    accent: [f32; 3],
    opening_m: f64,
    side: Option<[f64; 3]>,
) {
    let shell = mat([0.86, 0.87, 0.89], 0.35, 0.05, 0.0);
    let dark = mat([0.13, 0.14, 0.16], 0.4, 0.5, 0.0);
    let accent_m = mat(accent, 0.35, 0.1, 0.35);
    let last = frames.len() - 1;
    for w in frames[..last].windows(2) {
        rod(scene, c(w[0].0), c(w[1].0), LINK_R, shell.clone());
        sphere(scene, c(w[1].0), LINK_R, shell.clone());
    }
    // joint housings: joint i turns about frame i-1's z axis
    for (i, (p, z)) in frames.iter().take(6).enumerate() {
        let (p, z) = (c(*p), c(*z));
        let half = if i == 0 { 0.04 } else { 0.06 };
        // The last joint turns about the last link itself (+z towards the
        // tool): keep its housing behind the palm so the fingers show.
        let (lo, hi) = if i == 5 {
            (-2.0 * half, 0.0)
        } else {
            (-half, half)
        };
        rod(scene, p + z * lo, p + z * hi, LINK_R * 1.15, dark.clone());
        for (a, b) in [(lo - 0.004, lo + 0.012), (hi - 0.012, hi + 0.004)] {
            rod(scene, p + z * a, p + z * b, LINK_R * 1.18, accent_m.clone());
        }
    }
    // gripper on the last link
    let (p5, tip) = (c(frames[last - 1].0), c(frames[last].0));
    let along = (tip - p5).normalize_or_zero();
    let side = side
        .map(c)
        .map(|s| (s - along * s.dot(along)).normalize_or_zero())
        .filter(|s| s.length() > 0.5)
        .unwrap_or_else(|| along.any_orthonormal_vector());
    let palm = p5 + along * 0.025;
    rod(scene, p5, palm, 0.04, dark.clone());
    let half = (0.5 * opening_m).max(0.012);
    rod(
        scene,
        palm - side * (half + 0.012),
        palm + side * (half + 0.012),
        0.012,
        dark,
    );
    for s in [-1.0, 1.0] {
        let off = side * (half * s);
        rod(scene, palm + off, tip + off, 0.009, accent_m.clone());
    }
}

/// A hand at `at` whose forearm reaches in from above and outside.
pub(crate) fn hand(scene: &mut RenderScene, at: [f64; 3]) {
    let skin = mat([0.86, 0.60, 0.48], 0.6, 0.0, 0.0);
    let sleeve = mat([0.18, 0.27, 0.45], 0.8, 0.0, 0.0);
    let h = c(at);
    sphere(scene, h, HAND_R, skin.clone());
    let out = Vec3::new(at[0], 0.0, -at[1]).normalize_or_zero();
    let dir = (out * 0.55 + Vec3::Y * 0.83).normalize();
    let wrist = h + dir * (HAND_R * 0.9);
    let elbow = wrist + dir * 0.30;
    rod(scene, wrist, elbow, 0.035, skin);
    rod(scene, elbow, elbow + dir * 0.6, 0.055, sleeve);
}

/// Small glowing dots along a path.
pub(crate) fn dots(scene: &mut RenderScene, points: &[[f64; 3]], r: f64, rgb: [f32; 3]) {
    let m = mat(rgb, 0.5, 0.0, 1.3);
    for p in points {
        sphere(scene, c(*p), r, m.clone());
    }
}

/// A box at `centre` (Z-up) with local sizes `size` (x, y, z), rotated by
/// the Z-up quaternion `rot` given as `[x, y, z, w]`.
pub(crate) fn oriented_box(
    scene: &mut RenderScene,
    centre: [f64; 3],
    size: [f64; 3],
    rot: [f64; 4],
    m: PbrMaterial,
) {
    // The frame change is a proper rotation, so a rotation about a Z-up
    // axis is the same rotation about that axis converted.
    let axis = c([rot[0], rot[1], rot[2]]);
    let q = Quat::from_xyzw(axis.x, axis.y, axis.z, rot[3]).normalize();
    push(
        scene,
        VisualShape::Box {
            size_m: Vec3::new(size[0], size[2], size[1]),
        },
        Transform3::from_translation_rotation(c(centre), q),
        m,
    );
}
