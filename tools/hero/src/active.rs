//! `hero active OUT.gif`: active grasping. The camera's estimate of a bar
//! is off and the bar's weight is hidden; the planner grasps where its
//! belief says success is likeliest, feels what goes wrong and tries again.
//!
//! Nothing is scripted: each grasp is `ObjectBelief::best_grasp`, what it
//! does is `grasp_outcome` on the hidden true state, and the belief is
//! updated only from what the gripper would feel. Transit moves are planned
//! by the motion pipeline around the table and the believed bar; descents
//! and lifts are straight tool moves solved by full-pose IK.

use glam::{DAffine3, DMat3, DQuat, DVec3};
use image::Rgb;
use rne_render::RenderScene;
use robot_foresight::ForecastSet;
use robot_manipulation::{
    aligned_by_jaws, default_motion_pipeline, grasp_outcome, BarObject, GraspOutcome, ManipScene,
    ObjectBelief, ObjectState, ParallelGripper, SerialChain, TopDownGrasp,
};

use crate::hero::FPS;
use crate::hud::{self, Fonts};
use crate::montage::{aabb, chain, mount, pose, problem, v, HOME};
use crate::render::{orbit, Renderer};
use crate::scene::{self, LEARNED};

const PREGRASP_M: f64 = 0.15;
const LIFT_M: f64 = 0.12;
/// The slip is noticed once the bar has turned this far in the grip (rad).
const SLIP_NOTICED_RAD: f64 = 0.30;
const TORQUE_NOISE_NM: f64 = 0.02;

const POSE_DOTS: [f32; 3] = [0.35, 0.65, 1.0];
const COM_DOTS: [f32; 3] = [1.0, 0.62, 0.15];
/// A touch that met the bar.
pub(crate) const HIT: [f32; 3] = [0.93, 0.18, 0.15];
/// A touch that went past it.
pub(crate) const MISS: [f32; 3] = [0.55, 0.58, 0.62];
const WOOD: [f32; 3] = [0.72, 0.52, 0.30];
const STEEL: [f32; 3] = [0.60, 0.63, 0.68];

/// What the belief looks like in one frame.
#[derive(Clone)]
struct Snapshot {
    centres: Vec<[f64; 3]>,
    coms: Vec<[f64; 3]>,
    mean: ObjectState,
}

impl Snapshot {
    fn of(b: &ObjectBelief) -> Self {
        let n = b.particles().len() as f64;
        let z = b.object.top_z_m() + 0.004;
        let kept: Vec<&ObjectState> = b
            .particles()
            .iter()
            .zip(b.weights())
            .filter(|(_, w)| **w * n > 0.2)
            .map(|(p, _)| p)
            .take(160)
            .collect();
        Self {
            centres: kept.iter().map(|p| v(p.centre(z))).collect(),
            coms: kept.iter().map(|p| v(p.com_point(z + 0.002))).collect(),
            mean: b.mean(),
        }
    }
}

/// Where the true bar is drawn: its resting state plus how the gripper
/// carries it.
#[derive(Clone, Copy)]
struct BarPose {
    centre: DVec3,
    rot: DQuat,
}

struct Frame {
    q: Vec<f64>,
    opening: f64,
    bar: BarPose,
    belief: usize,
    contacts: Vec<(DVec3, [f32; 3])>,
    status: String,
    color: Rgb<u8>,
    attempt: usize,
    /// Failed grasps and probes so far.
    tally: (usize, usize),
}

struct Film {
    arm: std::sync::Arc<SerialChain>,
    object: BarObject,
    frames: Vec<Frame>,
    snaps: Vec<Snapshot>,
    contacts: Vec<(DVec3, [f32; 3])>,
    attempt: usize,
    status: (String, Rgb<u8>),
    q: Vec<f64>,
    opening: f64,
    bar: BarPose,
    /// Which end of the bar (+1 or -1 along it) is the heavy one.
    heavy_side: f64,
    /// Film time (s) at which the bar came up in the grip.
    pub(crate) lifted_s: Option<f64>,
    pub(crate) failed: usize,
    pub(crate) probes: usize,
}

impl Film {
    fn push(&mut self) {
        self.frames.push(Frame {
            q: self.q.clone(),
            opening: self.opening,
            bar: self.bar,
            belief: self.snaps.len() - 1,
            contacts: self.contacts.clone(),
            status: self.status.0.clone(),
            color: self.status.1,
            attempt: self.attempt,
            tally: (self.failed, self.probes),
        });
    }

    fn say(&mut self, s: impl Into<String>, color: Rgb<u8>) {
        self.status = (s.into(), color);
    }

    fn hold(&mut self, s: f64) {
        for _ in 0..(s * FPS).round() as usize {
            self.push();
        }
    }

    fn snap(&mut self, b: &ObjectBelief) {
        self.snaps.push(Snapshot::of(b));
    }

    /// Joint-space transit planned around the table and the believed bar.
    fn transit(&mut self, goal: &[f64], obstacles: &[robot_manipulation::Aabb]) {
        let p = problem(
            ManipScene {
                spheres: vec![],
                boxes: obstacles.to_vec(),
            },
            ForecastSet::empty(0.0),
            self.q.clone(),
            goal.to_vec(),
        );
        let d = default_motion_pipeline(11).decide(&p);
        let traj = d
            .selected()
            .unwrap_or_else(|| panic!("no transit:\n{}", d.summary()))
            .candidate
            .solution
            .clone();
        let end = traj.end_t_s();
        let n = (end * FPS).ceil() as usize;
        for i in 1..=n {
            self.q = traj.q_at((i as f64 / FPS).min(end)).expect("transit");
            self.push();
        }
    }

    /// A straight vertical tool move over `secs`, with a callback per frame
    /// given the tool height; stops early when it returns false.
    fn vertical(
        &mut self,
        g: &TopDownGrasp,
        z0: f64,
        z1: f64,
        secs: f64,
        mut each: impl FnMut(&mut Self, f64) -> bool,
    ) {
        let n = (secs * FPS).ceil() as usize;
        for i in 1..=n {
            let s = i as f64 / n as f64;
            let s = 0.5 - 0.5 * (std::f64::consts::PI * s).cos();
            let z = z0 + (z1 - z0) * s;
            self.q = ik(&self.arm, &tool_pose(g, z), &self.q);
            if !each(self, z) {
                self.push();
                return;
            }
            self.push();
        }
    }

    fn jaws(&mut self, to: f64, secs: f64, mut each: impl FnMut(&mut Self, f64)) {
        let from = self.opening;
        let n = (secs * FPS).ceil() as usize;
        for i in 1..=n {
            let s = i as f64 / n as f64;
            self.opening = from + (to - from) * s;
            each(self, s);
            self.push();
        }
    }
}

fn tool_pose(g: &TopDownGrasp, z: f64) -> DAffine3 {
    let zt = DVec3::NEG_Z;
    let x = g.closing_axis();
    DAffine3 {
        matrix3: DMat3::from_cols(x, zt.cross(x), zt),
        translation: DVec3::new(g.x_m, g.y_m, z),
    }
}

fn ik(arm: &SerialChain, target: &DAffine3, seed: &[f64]) -> Vec<f64> {
    let mut seeds = vec![seed.to_vec(), HOME.to_vec()];
    for k in 0..6 {
        let mut s = HOME.to_vec();
        s[3] += 0.8 * f64::from(k) - 2.0;
        s[5] += 0.6 * f64::from(k);
        seeds.push(s);
    }
    for s in seeds {
        if let Ok(r) = arm.solve_pose_ik(*target, &s, 200) {
            if r.position_error_m < 1e-3 && r.orientation_error_rad < 1e-2 {
                return r.q;
            }
        }
    }
    panic!("no IK for {target:?}");
}

fn resting(object: &BarObject, s: &ObjectState) -> BarPose {
    BarPose {
        centre: s.centre(object.centre_z_m()),
        rot: DQuat::from_rotation_z(s.yaw_rad),
    }
}

/// The bar turning between the fingers while the tool rises `dz` above
/// the grasp: its heavy end stays on the table.
fn pivoting(
    object: &BarObject,
    s: &ObjectState,
    g: &TopDownGrasp,
    grasp_z: f64,
    dz: f64,
) -> (BarPose, f64) {
    let grasp = DVec3::new(g.x_m, g.y_m, grasp_z);
    let (_, v_g) = s.local(grasp);
    let sign = (s.com_m - v_g).signum();
    let heavy = s.along() * sign;
    let reach = 0.5 * object.size_m.y - v_g * sign;
    // depth of the bar's underside below the grasp point
    let h = grasp_z - object.base_z_m;
    // reach sin(phi) + h cos(phi) = dz + h, by bisection on [0, pi/2]
    let (mut lo, mut hi) = (0.0_f64, std::f64::consts::FRAC_PI_2);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        if reach * mid.sin() + h * mid.cos() < dz + h {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let phi = lo;
    let turn = DQuat::from_axis_angle(DVec3::Z.cross(heavy).normalize(), phi);
    let rest = resting(object, s);
    let centre = grasp + DVec3::Z * dz + turn * (rest.centre - grasp);
    (
        BarPose {
            centre,
            rot: turn * rest.rot,
        },
        phi,
    )
}

fn lifted(object: &BarObject, s: &ObjectState, dz: f64) -> BarPose {
    let mut p = resting(object, s);
    p.centre.z += dz;
    p
}

fn lerp_state(a: &ObjectState, b: &ObjectState, t: f64) -> ObjectState {
    ObjectState {
        x_m: a.x_m + (b.x_m - a.x_m) * t,
        y_m: a.y_m + (b.y_m - a.y_m) * t,
        yaw_rad: a.yaw_rad + (b.yaw_rad - a.yaw_rad) * t,
        com_m: a.com_m + (b.com_m - a.com_m) * t,
    }
}

/// Standard deviation (m) of the particle centres across the mean bar.
fn across_spread(b: &ObjectBelief) -> f64 {
    let m = b.mean();
    let a = m.across();
    b.particles()
        .iter()
        .zip(b.weights())
        .map(|(p, w)| w * (DVec3::new(p.x_m - m.x_m, p.y_m - m.y_m, 0.0).dot(a)).powi(2))
        .sum::<f64>()
        .sqrt()
}

fn pct(p: f64) -> String {
    format!("{:.0}%", 100.0 * p)
}

fn cm(m: f64) -> String {
    format!("{:.1} cm", 100.0 * m)
}

/// The shared scene: a bar the camera has misplaced, with a hidden heavy end.
struct Setup {
    pub(crate) arm: std::sync::Arc<SerialChain>,
    pub(crate) object: BarObject,
    pub(crate) gripper: ParallelGripper,
    pub(crate) truth: ObjectState,
    pub(crate) belief: ObjectBelief,
    pub(crate) table: [robot_manipulation::Aabb; 2],
    /// Tool (fingertip) height of a grasp: 3 cm into the bar's 8 cm.
    pub(crate) zc: f64,
    pub(crate) ready: Vec<f64>,
}

fn setup() -> Setup {
    let arm = chain();
    let object = BarObject {
        size_m: DVec3::new(0.05, 0.26, 0.08),
        base_z_m: -0.22,
        mass_kg: 0.6,
    };
    let gripper = ParallelGripper::default();
    // what the camera reports, and what is really there
    let estimate = ObjectState {
        x_m: 0.45,
        y_m: -0.22,
        yaw_rad: 0.0,
        com_m: 0.0,
    };
    let truth = ObjectState {
        x_m: 0.477,
        y_m: -0.23,
        yaw_rad: 0.08,
        com_m: -0.07,
    };
    let belief = ObjectBelief::gaussian(
        object,
        gripper,
        estimate,
        ObjectState {
            x_m: 0.022,
            y_m: 0.015,
            yaw_rad: 0.12,
            com_m: 0.06,
        },
        400,
        7,
    );
    let table_top = object.base_z_m;
    let table = [
        aabb([0.30, -0.42, table_top - 0.03], [0.62, -0.02, table_top]),
        aabb([0.43, -0.25, -0.80], [0.49, -0.19, table_top - 0.03]),
    ];
    let zc = object.top_z_m() - 0.03;
    // ready pose: high over the camera's estimate
    let over = TopDownGrasp {
        x_m: estimate.x_m,
        y_m: estimate.y_m,
        yaw_rad: 0.0,
    };
    let ready = ik(&arm, &tool_pose(&over, zc + 0.32), &HOME);
    Setup {
        arm,
        object,
        gripper,
        truth,
        belief,
        table,
        zc,
        ready,
    }
}

impl Film {
    pub(crate) fn new(setup: &Setup) -> Self {
        let mut film = Self {
            arm: setup.arm.clone(),
            object: setup.object,
            frames: Vec::new(),
            snaps: Vec::new(),
            contacts: Vec::new(),
            attempt: 0,
            status: (String::new(), hud::FG),
            q: setup.ready.clone(),
            opening: setup.gripper.opening_m,
            bar: resting(&setup.object, &setup.truth),
            heavy_side: setup.truth.com_m.signum(),
            lifted_s: None,
            failed: 0,
            probes: 0,
        };
        film.snap(&setup.belief);
        film
    }

    /// Obstacles of a transit: the mount, the table and the believed bar.
    pub(crate) fn obstacles(
        &self,
        belief: &ObjectBelief,
        table: &[robot_manipulation::Aabb],
    ) -> Vec<robot_manipulation::Aabb> {
        let object = self.object;
        let mut obstacles = mount();
        obstacles.extend_from_slice(table);
        let m = belief.mean();
        let half = DVec3::new(
            0.5 * object.size_m.x + 0.02,
            0.5 * object.size_m.y + 0.02,
            0.0,
        );
        let span = (m.across() * half.x).abs() + (m.along() * half.y).abs();
        obstacles.push(aabb(
            [m.x_m - span.x, m.y_m - span.y, object.base_z_m],
            [m.x_m + span.x, m.y_m + span.y, object.top_z_m() + 0.01],
        ));
        obstacles
    }
}

/// Grasps at `g` and lifts the true bar if the grasp holds, feeding what
/// the gripper feels into `belief`. Messages are prefixed by `label`.
/// Returns whether the bar was lifted.
#[allow(clippy::too_many_arguments)]
fn grasp_attempt(
    film: &mut Film,
    setup: &Setup,
    belief: &mut ObjectBelief,
    truth: &mut ObjectState,
    g: &TopDownGrasp,
    rng: &mut robot_foresight::SplitMix64,
    label: &str,
) -> bool {
    let (object, gripper, zc) = (setup.object, setup.gripper, setup.zc);
    let q_pre = ik(&film.arm, &tool_pose(g, zc + PREGRASP_M), &film.q);
    let obstacles = film.obstacles(belief, &setup.table);
    film.transit(&q_pre, &obstacles);

    let outcome = grasp_outcome(&object, &gripper, truth, g);
    eprintln!("{label}: {g:?} -> {outcome:?}");
    film.say(format!("{label} · coming down"), hud::BLUE);
    match outcome {
        GraspOutcome::LandsOnTop(i) => {
            let tips = g.fingertips(&gripper, object.top_z_m());
            // stop when the fingertip meets the top face
            film.vertical(g, zc + PREGRASP_M, zc, 1.1, |f, z| z > f.object.top_z_m());
            film.contacts.push((tips[i], HIT));
            film.failed += 1;
            film.say("failed · a finger landed on top", hud::HAND);
            film.hold(1.2);
            let before = across_spread(belief);
            belief.observe_over(tips[i], 0.002);
            belief.observe_clear(tips[1 - i], 0.002);
            film.snap(belief);
            film.say(
                format!(
                    "learned · across ±{} → ±{}",
                    cm(before),
                    cm(across_spread(belief))
                ),
                LEARNED_RGB,
            );
            film.hold(1.2);
            film.vertical(g, object.top_z_m(), zc + PREGRASP_M, 0.7, |_, _| true);
            false
        }
        GraspOutcome::Misses => {
            film.vertical(g, zc + PREGRASP_M, zc, 1.1, |_, _| true);
            film.jaws(0.02, 0.4, |_, _| {});
            film.failed += 1;
            film.say("failed · closed on air", hud::HAND);
            film.hold(0.8);
            for t in g.fingertips(&gripper, zc) {
                belief.observe_clear(t, 0.002);
            }
            film.snap(belief);
            film.jaws(gripper.opening_m, 0.3, |_, _| {});
            film.vertical(g, zc, zc + PREGRASP_M, 0.7, |_, _| true);
            false
        }
        GraspOutcome::Slips { torque_nm } | GraspOutcome::Holds { torque_nm } => {
            film.vertical(g, zc + PREGRASP_M, zc, 1.1, |_, _| true);
            let width = object.size_m.x;
            let (from, to) = (*truth, aligned_by_jaws(truth, g));
            film.say("jaws close · squaring the bar up", hud::BLUE);
            film.jaws(width, 0.5, |f, s| {
                let k = ((s - 0.4) / 0.6).clamp(0.0, 1.0);
                f.bar = resting(&f.object, &lerp_state(&from, &to, k));
            });
            *truth = to;
            belief.observe_jaws_aligned(g);
            film.snap(belief);
            film.hold(0.3);
            let measured = torque_nm + TORQUE_NOISE_NM * (2.0 * rng.next_f64() - 1.0);
            film.say(
                format!("lifting · wrist torque {measured:.2} N·m"),
                hud::BLUE,
            );
            if outcome.holds() {
                let t = *truth;
                film.vertical(g, zc, zc + LIFT_M, 1.2, |f, z| {
                    f.bar = lifted(&f.object, &t, z - zc);
                    true
                });
                belief.observe_wrist_torque(g, measured, TORQUE_NOISE_NM);
                film.snap(belief);
                film.lifted_s = Some(film.frames.len() as f64 / FPS);
                return true;
            }
            let t = *truth;
            let mut top = zc;
            film.vertical(g, zc, zc + LIFT_M, 1.4, |f, z| {
                let (bar, phi) = pivoting(&f.object, &t, g, zc, z - zc);
                f.bar = bar;
                top = z;
                phi < SLIP_NOTICED_RAD
            });
            film.failed += 1;
            film.say("failed · the heavy end stays down", hud::HAND);
            film.hold(1.0);
            belief.observe_wrist_torque(g, measured, TORQUE_NOISE_NM);
            film.snap(belief);
            let after = belief.mean_com_point(0.0);
            let grasp_pt = DVec3::new(g.x_m, g.y_m, 0.0);
            film.say(
                format!(
                    "learned · weight {} from the grip",
                    cm(after.distance(grasp_pt))
                ),
                LEARNED_RGB,
            );
            film.vertical(g, top, zc, 0.8, |f, z| {
                f.bar = pivoting(&f.object, &t, g, zc, z - zc).0;
                true
            });
            film.bar = resting(&object, truth);
            film.hold(0.6);
            film.jaws(gripper.opening_m, 0.3, |_, _| {});
            film.vertical(g, zc, zc + PREGRASP_M, 0.7, |_, _| true);
            false
        }
    }
}

/// The reactive policy: grasp where success is likeliest, learn from each
/// failure, try again.
fn reactive(setup: &Setup, intro: impl Fn(&mut Film)) -> Film {
    let mut film = Film::new(setup);
    intro(&mut film);
    let (mut belief, mut truth) = (setup.belief.clone(), setup.truth);
    let mut rng = robot_foresight::SplitMix64::new(3);
    for attempt in 1..=6 {
        film.attempt = attempt;
        let (g, p) = belief.best_grasp(0.005);
        film.say(
            format!("grasp {attempt} · P(lift) {}", pct(p)),
            hud::BLUE,
        );
        film.hold(0.4);
        if grasp_attempt(
            &mut film,
            setup,
            &mut belief,
            &mut truth,
            &g,
            &mut rng,
            &format!("grasp {attempt}"),
        ) {
            film.say(
                format!("lifted · on grasp {attempt}, {} failed", film.failed),
                LEARNED_RGB,
            );
            break;
        }
    }
    film
}

pub(crate) fn run(out: &std::path::Path) {
    let setup = setup();
    let mut film = reactive(&setup, |film| {
        film.say(
            format!(
                "camera estimate · position ±{} · weight distribution unknown",
                cm(setup.belief.position_spread_m())
            ),
            hud::FG,
        );
        film.hold(1.8);
    });
    film.hold(2.4);
    render(&film, &setup.table, out);
}

const LEARNED_RGB: Rgb<u8> = hud::LEARNED;

mod probe;
pub(crate) use probe::run as run_probe;

fn render(film: &Film, table: &[robot_manipulation::Aabb], out: &std::path::Path) {
    let mut renderer = Renderer::new();
    let fonts = Fonts::load();
    let mut frames = vec![hud::title_card(
        &fonts,
        "Active grasping",
        &[
            "the camera is off and the weight is hidden: fail, feel, try again",
            "belief over pose and centre of mass · updated from touch, the jaws and wrist torque",
        ],
    ); (1.6 * FPS) as usize];
    let cam_v: Vec<f64> = std::env::var("HERO_CAM")
        .unwrap_or_else(|_| "0.35,1.2,0.9".into())
        .split(',')
        .map(|x| x.parse().expect("HERO_CAM=yaw,pitch,dist"))
        .collect();
    let cam = orbit(cam_v[0], cam_v[1], cam_v[2], [0.46, -0.20, -0.17]);
    let only: Option<usize> = std::env::var("HERO_ONLY").ok().and_then(|s| s.parse().ok());
    let mut last_belief = usize::MAX;
    // HERO_EVERY=n renders every n-th frame only (for iterating on the look).
    let every: usize = std::env::var("HERO_EVERY")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1);
    for (i, f) in film
        .frames
        .iter()
        .enumerate()
        .filter(|(i, _)| i % every == 0 && only.is_none_or(|o| o == *i))
    {
        let s = scene_of(film, f, table);
        let img = renderer.render(&s, hud::W, hud::PANEL_H, &cam);
        let mut frame = hud::compose_single(
            &fonts,
            &img,
            "Active grasping",
            "blue dots: where the bar may be · orange: where its weight may be",
            hud::BLUE,
            &f.status,
            f.color,
            None,
        );
        if f.attempt > 0 {
            hud::corner(&mut frame, &fonts, &format!("attempt {}", f.attempt));
        }
        frames.push(frame);
        if f.belief != last_belief || i % 50 == 0 {
            eprintln!("frame {i}/{}", film.frames.len());
            last_belief = f.belief;
        }
    }
    crate::finish(out, &frames);
}

/// The 3-D scene of one frame: the table, the true bar, the belief, the
/// contacts and the arm.
fn scene_of(film: &Film, f: &Frame, table: &[robot_manipulation::Aabb]) -> RenderScene {
    let object = film.object;
    let mut s = RenderScene::new();
    scene::stage(&mut s);
    for b in table {
        scene::obstacle(&mut s, v(b.min_m), v(b.max_m), [0.30, 0.22, 0.16]);
    }
    // the true bar: wood with a steel head at its heavy end
    let (sx, sy, sz) = (object.size_m.x, object.size_m.y, object.size_m.z);
    let head = 0.07;
    let wood_len = sy - head;
    for (off, len, rgb, grow) in [
        (
            -film.heavy_side * (0.5 * sy - 0.5 * wood_len),
            wood_len,
            WOOD,
            0.0,
        ),
        (
            film.heavy_side * (0.5 * sy - 0.5 * head),
            head,
            STEEL,
            0.004,
        ),
    ] {
        let centre = f.bar.centre + f.bar.rot * DVec3::new(0.0, off, 0.0);
        let r = f.bar.rot;
        scene::oriented_box(
            &mut s,
            v(centre),
            [sx + grow, len, sz + grow],
            [r.x, r.y, r.z, r.w],
            scene::mat(
                rgb,
                if grow > 0.0 { 0.35 } else { 0.7 },
                if grow > 0.0 { 0.3 } else { 0.0 },
                0.0,
            ),
        );
    }
    // the belief
    let snap = &film.snaps[f.belief];
    scene::dots(&mut s, &snap.centres, 0.0038, POSE_DOTS);
    scene::dots(&mut s, &snap.coms, 0.0038, COM_DOTS);
    outline(&mut s, &object, &snap.mean);
    for (c, rgb) in &f.contacts {
        scene::dots(&mut s, &[v(*c + DVec3::Z * 0.004)], 0.014, *rgb);
    }
    let q = &f.q;
    scene::arm(
        &mut s,
        &pose(&film.arm, q),
        LEARNED,
        f.opening,
        Some(v(film.arm.end_effector(q).matrix3.x_axis)),
    );
    s
}

/// The belief's mean bar as a thin wireframe on the table.
fn outline(s: &mut RenderScene, object: &BarObject, m: &ObjectState) {
    let (a, b) = (
        m.across() * (0.5 * object.size_m.x),
        m.along() * (0.5 * object.size_m.y),
    );
    let c = m.centre(0.0);
    let m_ = scene::mat(POSE_DOTS, 0.5, 0.0, 1.0);
    for z in [object.base_z_m + 0.002, object.top_z_m() + 0.002] {
        let corners = [c + a + b, c - a + b, c - a - b, c + a - b].map(|p| DVec3::new(p.x, p.y, z));
        for k in 0..4 {
            scene::rod(
                s,
                scene::c(v(corners[k])),
                scene::c(v(corners[(k + 1) % 4])),
                0.0018,
                m_.clone(),
            );
        }
    }
    for p in [c + a + b, c - a + b, c - a - b, c + a - b] {
        scene::rod(
            s,
            scene::c([p.x, p.y, object.base_z_m]),
            scene::c([p.x, p.y, object.top_z_m() + 0.002]),
            0.0018,
            m_.clone(),
        );
    }
}
