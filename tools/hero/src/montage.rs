//! `hero montage OUT.gif`: four scenes planned here with `robot_manipulation`
//! and rendered with RNE.
//!
//! 1. A hand reaches into the sweep and out again; the direct sweep is
//!    retimed around its forecast.
//! 2. The `arm_shared_workspace` example: classical sweep vs learned route.
//! 3. A post blocks the direct sweep; RRT-Connect goes around it.
//! 4. Antipodal grasps on a box, IK-certified, reached by the motion
//!    pipeline.
//!
//! Scenes 1, 3 and 4 plan against the floor, the arm's mount and the table
//! drawn with them; scene 2 is the example exactly (no static obstacles).

use std::sync::Arc;

use glam::DVec3;
use image::{Rgb, RgbImage};
use rne_render::RenderScene;
use robot_foresight::{
    AgentForecast, FnModel, ForecastSet, HybridPipeline, TimedState, TrajectoryMode,
};
use robot_manipulation::{
    default_grasp_pipeline, default_motion_pipeline, Aabb, GraspCandidate, GraspProblem,
    JointTrajectory, LearnedGraspScorer, LearnedViaPointProposer, ManipScene, MotionProblem,
    PointCloud, ReachabilityCertifier, SerialChain,
};

use crate::hero::{self, SplitFrame, FPS};
use crate::hud::{self, Fonts, Status};
use crate::render::{orbit, Renderer};
use crate::scene::{self, ArmPose, BLUE, CLASSICAL, FLOOR_Z, HAND, LEARNED};

pub(crate) const HOME: [f64; 6] = [-0.8, -0.4, 0.8, 0.0, 0.0, 0.0];
const SHOTS: usize = 4;

pub(crate) fn chain() -> Arc<SerialChain> {
    Arc::new(SerialChain::six_dof_arm(DVec3::ZERO))
}

pub(crate) fn v(p: DVec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

pub(crate) fn pose(chain: &SerialChain, q: &[f64]) -> ArmPose {
    chain
        .frames(q)
        .iter()
        .map(|f| (v(f.translation), v(f.matrix3.z_axis)))
        .collect()
}

fn tip(chain: &SerialChain, q: &[f64]) -> [f64; 3] {
    v(chain.end_effector(q).translation)
}

fn goal() -> Vec<f64> {
    let mut g = HOME;
    g[0] = 0.8;
    g.to_vec()
}

fn mid_tip(chain: &SerialChain) -> DVec3 {
    let mut mid = HOME;
    mid[0] = 0.0;
    chain.end_effector(&mid).translation
}

pub(crate) fn aabb(min: [f64; 3], max: [f64; 3]) -> Aabb {
    Aabb {
        min_m: DVec3::from_array(min),
        max_m: DVec3::from_array(max),
    }
}

/// The floor and the mount drawn by `scene::stage`, as planning obstacles.
pub(crate) fn mount() -> Vec<Aabb> {
    vec![
        aabb([-2.0, -2.0, FLOOR_Z - 0.2], [2.5, 2.0, FLOOR_Z]),
        aabb([-0.72, -0.07, FLOOR_Z], [-0.58, 0.07, 0.02]),
        aabb([-0.65, -0.025, -0.075], [-0.09, 0.025, 0.025]),
        aabb([-0.095, -0.10, -0.03], [-0.075, 0.10, 0.13]),
    ]
}

pub(crate) fn problem(
    scene: ManipScene,
    forecast: ForecastSet,
    start: Vec<f64>,
    goal: Vec<f64>,
) -> MotionProblem {
    MotionProblem {
        chain: chain(),
        scene: Arc::new(scene),
        forecast: Arc::new(forecast),
        start_q: start,
        goal_q: goal,
        start_t_s: 0.0,
        risk_threshold: 0.01,
        max_duration_s: 10.0,
    }
}

fn hand_agent(states: Vec<TimedState>) -> ForecastSet {
    ForecastSet {
        created_at_s: 0.0,
        horizon_s: 5.0,
        agents: vec![AgentForecast {
            agent_id: 1,
            radius_m: 0.06,
            half_height_m: 0.0,
            sigma0_m: 0.01,
            sigma_growth_mps: 0.0,
            modes: vec![TrajectoryMode {
                probability: 1.0,
                states,
            }],
        }],
    }
}

fn state(t_s: f64, p: DVec3) -> TimedState {
    TimedState {
        t_s,
        position_m: p,
        velocity_mps: DVec3::ZERO,
    }
}

fn hand_at(f: &ForecastSet, t: f64) -> [f64; 3] {
    v(f.agents[0].modes[0].position_at(t).expect("hand state"))
}

/// Frame times of a shot `len_s` long followed by a `hold_s` hold.
fn times(len_s: f64, hold_s: f64) -> Vec<f64> {
    let n = (len_s * FPS).ceil() as usize;
    let mut t: Vec<f64> = (0..=n).map(|i| (i as f64 / FPS).min(len_s)).collect();
    t.extend(std::iter::repeat_n(len_s, (hold_s * FPS) as usize));
    t
}

fn trail(chain: &SerialChain, traj: &JointTrajectory, t: f64) -> Vec<[f64; 3]> {
    (0..)
        .map(|i| f64::from(i) * 0.02)
        .take_while(|s| *s <= t + 1e-9)
        .map(|s| tip(chain, &traj.q_at(s).expect("trajectory")))
        .collect()
}

fn is_waiting(traj: &JointTrajectory, t: f64) -> bool {
    t > 0.1 && t < traj.end_t_s() && traj.q_at(t) == traj.q_at(t - 0.06)
}

struct Ctx {
    renderer: Renderer,
    fonts: Fonts,
    frames: Vec<RgbImage>,
}

impl Ctx {
    fn single(
        &mut self,
        s: &RenderScene,
        cam: &rne_render_wgpu::CameraOrbit,
        index: usize,
        labels: (&str, &str, Rgb<u8>),
        status: (&str, Rgb<u8>),
        t: Option<f64>,
    ) {
        let img = self.renderer.render(s, hud::W, hud::PANEL_H, cam);
        let mut out = hud::compose_single(
            &self.fonts,
            &img,
            labels.0,
            labels.1,
            labels.2,
            status.0,
            status.1,
            t,
        );
        hud::badge(&mut out, &self.fonts, index, SHOTS);
        self.frames.push(out);
    }
}

pub(crate) fn run(out: &std::path::Path) {
    let mut ctx = Ctx {
        renderer: Renderer::new(),
        fonts: Fonts::load(),
        frames: Vec::new(),
    };
    let card = hud::title_card(
        &ctx.fonts,
        "robot-manipulation",
        &[
            "arm motion and grasp planning around a world that keeps moving",
            "Rust · every frame from planner output · rendered with Robot Native Engine",
        ],
    );
    // HERO_SHOT=n renders only shot n (for iterating on one).
    let only: Option<usize> = std::env::var("HERO_SHOT").ok().and_then(|s| s.parse().ok());
    if only.is_none() {
        ctx.frames
            .extend(std::iter::repeat_n(card, (1.6 * FPS) as usize));
    }
    let shots: [fn(&mut Ctx); SHOTS] = [reach_in_and_out, classical_vs_learned, post, grasp];
    for (i, shot) in shots.iter().enumerate() {
        if only.is_none_or(|o| o == i + 1) {
            shot(&mut ctx);
            eprintln!("shot {} done ({} frames)", i + 1, ctx.frames.len());
        }
    }
    crate::finish(out, &ctx.frames);
}

/// Shot 1: a hand reaches into the sweep and out again.
fn reach_in_and_out(ctx: &mut Ctx) {
    let arm = chain();
    let at = mid_tip(&arm);
    let out = DVec3::new(at.x, at.y, 0.0).normalize() * 0.45 + DVec3::Z * 0.30;
    let forecast = hand_agent(vec![
        state(0.0, at + out),
        state(0.7, at),
        state(1.4, at),
        state(2.1, at + out),
    ]);
    let p = problem(
        ManipScene {
            spheres: vec![],
            boxes: mount(),
        },
        forecast.clone(),
        HOME.to_vec(),
        goal(),
    );
    let d = default_motion_pipeline(3).decide(&p);
    let sel = d
        .selected()
        .unwrap_or_else(|| panic!("shot 1 has no certified motion:\n{}", d.summary()));
    let traj = sel.candidate.solution.clone();
    eprintln!(
        "shot 1: {} arrives {:.2} s, waits {:.2} s",
        sel.candidate.proposer,
        traj.end_t_s(),
        traj.wait_time_s()
    );
    let path: Vec<[f64; 3]> = (0..=42)
        .map(|k| hand_at(&forecast, f64::from(k) * 0.05))
        .collect();
    let cam = orbit(0.35, 0.80, 2.45, [0.42, -0.05, -0.05]);
    for t in times(traj.end_t_s() + 0.3, 1.0) {
        let q = traj.q_at(t).expect("trajectory");
        let mut s = RenderScene::new();
        scene::stage(&mut s);
        scene::dots(&mut s, &path, 0.006, HAND);
        scene::hand(&mut s, hand_at(&forecast, t));
        scene::arm(&mut s, &pose(&arm, &q), BLUE, 0.044, None);
        scene::dots(&mut s, &trail(&arm, &traj, t), 0.008, BLUE);
        let status = if t >= traj.end_t_s() {
            (
                format!(
                    "arrived {:.2} s · waited {:.2} s · certified",
                    traj.end_t_s(),
                    traj.wait_time_s()
                ),
                hud::LEARNED,
            )
        } else if is_waiting(&traj, t) {
            ("yielding to the hand's forecast…".to_owned(), hud::HAND)
        } else {
            ("moving".to_owned(), hud::FG)
        };
        ctx.single(
            &s,
            &cam,
            1,
            (
                "A hand reaches in and out",
                "the path is retimed around the hand's forecast: slow, wait, resume",
                hud::BLUE,
            ),
            (&status.0, status.1),
            Some(t),
        );
    }
}

/// Shot 2: the arm_shared_workspace example.
fn classical_vs_learned(ctx: &mut Ctx) {
    let arm = chain();
    let at = mid_tip(&arm);
    let forecast = hand_agent(vec![
        state(0.0, at),
        state(2.0, at),
        TimedState {
            t_s: 2.5,
            position_m: at + DVec3::Z * 0.8,
            velocity_mps: DVec3::Z * 1.6,
        },
    ]);
    let p = problem(
        ManipScene::default(),
        forecast.clone(),
        HOME.to_vec(),
        goal(),
    );
    let prior = FnModel::new("motion_prior_standin_v0", 15, 6, |x: &[f32]| {
        let mut via: Vec<f32> = (0..6).map(|i| 0.5 * (x[i] + x[6 + i])).collect();
        via[1] -= 1.0;
        via[2] -= 0.6;
        via
    });
    let d = default_motion_pipeline(166)
        .with_proposer(LearnedViaPointProposer::new(prior, 6).expect("prior shape"))
        .decide(&p);
    let direct = d
        .evaluated
        .iter()
        .find(|e| e.candidate.proposer == "direct_joint")
        .expect("direct")
        .candidate
        .solution
        .clone();
    let learned = d.selected().expect("certified").candidate.solution.clone();
    let panels = hero::panels(direct.end_t_s(), learned.end_t_s());
    let len = direct.end_t_s() + 0.6;
    for t in times(len, 1.0) {
        let arms = [&direct, &learned].map(|tr| pose(&arm, &tr.q_at(t).expect("trajectory")));
        let trails = [&direct, &learned].map(|tr| trail(&arm, tr, t));
        let statuses = [&direct, &learned].map(|tr| {
            if t >= tr.end_t_s() {
                Status::Arrived
            } else if is_waiting(tr, t) {
                Status::Waiting
            } else {
                Status::Moving
            }
        });
        let f = SplitFrame {
            t,
            hand: hand_at(&forecast, t),
            arms: [&arms[0], &arms[1]],
            trails: [&trails[0], &trails[1]],
            statuses,
        };
        let mut img = hero::split_frame(&mut ctx.renderer, &ctx.fonts, &panels, v(at), &f, len);
        hud::badge(&mut img, &ctx.fonts, 2, SHOTS);
        ctx.frames.push(img);
    }
}

/// Shot 3: a post blocks the direct sweep.
fn post(ctx: &mut Ctx) {
    let arm = chain();
    let at = mid_tip(&arm);
    let (pmin, pmax) = (
        [at.x - 0.08, at.y - 0.08, FLOOR_Z],
        [at.x + 0.08, at.y + 0.08, at.z + 0.06],
    );
    let mut boxes = mount();
    boxes.push(aabb(pmin, pmax));
    let p = problem(
        ManipScene {
            spheres: vec![],
            boxes,
        },
        ForecastSet::empty(0.0),
        HOME.to_vec(),
        goal(),
    );
    let d = default_motion_pipeline(2).decide(&p);
    assert!(
        d.proposer_failures
            .iter()
            .any(|f| f.proposer == "direct_joint"),
        "{}",
        d.summary()
    );
    let sel = d
        .selected()
        .unwrap_or_else(|| panic!("shot 3 has no certified motion:\n{}", d.summary()));
    let traj = sel.candidate.solution.clone();
    eprintln!(
        "shot 3: {} arrives {:.2} s",
        sel.candidate.proposer,
        traj.end_t_s()
    );
    let g = goal();
    let ghost: Vec<[f64; 3]> = (0..=40)
        .map(|k| {
            let u = f64::from(k) / 40.0;
            let q: Vec<f64> = HOME.iter().zip(&g).map(|(a, b)| a + (b - a) * u).collect();
            tip(&arm, &q)
        })
        .collect();
    let cam = orbit(0.35, 0.80, 2.45, [0.42, -0.05, -0.12]);
    for t in times(traj.end_t_s() + 0.3, 1.2) {
        let q = traj.q_at(t).expect("trajectory");
        let mut s = RenderScene::new();
        scene::stage(&mut s);
        scene::obstacle(&mut s, pmin, pmax, [0.62, 0.48, 0.20]);
        scene::dots(&mut s, &ghost, 0.006, HAND);
        scene::arm(&mut s, &pose(&arm, &q), CLASSICAL, 0.044, None);
        scene::dots(&mut s, &trail(&arm, &traj, t), 0.008, CLASSICAL);
        let status = if t >= traj.end_t_s() {
            format!(
                "arrived {:.2} s · rrt-connect + shortcut · certified",
                traj.end_t_s()
            )
        } else {
            "direct sweep (red) collides · rrt-connect goes around".to_owned()
        };
        let color = if t >= traj.end_t_s() {
            hud::CLASSICAL
        } else {
            hud::FG
        };
        ctx.single(
            &s,
            &cam,
            3,
            (
                "A post blocks the sweep",
                "RRT-Connect around the static scene, shortcut, then retimed",
                hud::CLASSICAL,
            ),
            (&status, color),
            Some(t),
        );
    }
}

/// Shot 4: antipodal grasps, IK-certified, reached by the motion pipeline.
fn grasp(ctx: &mut Ctx) {
    let arm = chain();
    let (centre, size) = (DVec3::new(0.45, -0.25, 0.16), DVec3::new(0.05, 0.12, 0.16));
    let top = centre.z - size.z / 2.0;
    let table = [
        aabb(
            [centre.x - 0.06, centre.y - 0.08, top - 0.03],
            [centre.x + 0.06, centre.y + 0.08, top],
        ),
        aabb(
            [centre.x - 0.03, centre.y - 0.03, FLOOR_Z],
            [centre.x + 0.03, centre.y + 0.03, top - 0.03],
        ),
    ];
    let cloud = Arc::new(PointCloud::sample_box(centre, size, 0.01));
    let gp = GraspProblem {
        cloud: cloud.clone(),
        chain: arm.clone(),
        seed_q: HOME.to_vec(),
        max_width_m: 0.085,
        friction_coefficient: 0.4,
        // far enough that the tool's 5 cm collision sphere clears the object
        pregrasp_offset_m: 0.16,
    };
    let scorer = FnModel::new("grasp_success_standin_v0", 6, 1, |x: &[f32]| {
        vec![4.0 - 40.0 * x[5] - 3.0 * (x[1] + x[2])]
    });
    let pipeline: HybridPipeline<_, _> = default_grasp_pipeline(166)
        .with_critic(1.0, LearnedGraspScorer::new(scorer).expect("scorer shape"));
    let gd = pipeline.decide(&gp);
    let best: GraspCandidate = gd.selected().expect("certified grasp").candidate.solution;
    let mut cands: Vec<(GraspCandidate, bool)> = gd
        .evaluated
        .iter()
        .map(|e| (e.candidate.solution, e.is_selectable()))
        .collect();
    cands.sort_by_key(|c| std::cmp::Reverse(c.1));
    let n_ok = cands.iter().filter(|c| c.1).count();

    // the reach: home -> pre-grasp -> grasp, each planned against the table
    let pre = best.center_m - best.approach_axis * gp.pregrasp_offset_m;
    // The certifier's own pose-IK solutions: approach and jaw direction match.
    let configs = ReachabilityCertifier::default()
        .grasp_configurations(&gp, &best)
        .expect("certified grasp");
    let (q_pre, q_grasp) = (configs.pregrasp_q.clone(), configs.grasp_q.clone());
    eprintln!(
        "shot 4: {n_ok} certified grasps, pose IK errors {:.1e} m {:.1e} rad",
        configs.position_error_m, configs.orientation_error_rad
    );
    let mut boxes = mount();
    boxes.extend(table);
    // The reach to the pre-grasp avoids the object too; the final approach
    // is where the gripper meets it, so only the table is checked there.
    let object = aabb(v(centre - size / 2.0), v(centre + size / 2.0));
    let plan = |a: &[f64], b: &[f64], seed, with_object: bool| {
        let mut boxes = boxes.clone();
        if with_object {
            boxes.push(object);
        }
        let p = problem(
            ManipScene {
                spheres: vec![],
                boxes,
            },
            ForecastSet::empty(0.0),
            a.to_vec(),
            b.to_vec(),
        );
        let d = default_motion_pipeline(seed).decide(&p);
        d.selected()
            .unwrap_or_else(|| panic!("shot 4 has no certified reach:\n{}", d.summary()))
            .candidate
            .solution
            .clone()
    };
    let leg1 = plan(&HOME, &q_pre, 4, true);
    let leg2 = plan(&q_pre, &q_grasp, 5, false);
    let (show_s, t1) = (1.4, leg1.end_t_s());
    let t2 = t1 + leg2.end_t_s();
    let close_s = 0.3;
    let q_at = |t: f64| -> Vec<f64> {
        let m = t - show_s;
        if m <= t1 {
            leg1.q_at(m.max(0.0)).expect("leg 1")
        } else {
            leg2.q_at(m - t1).expect("leg 2")
        }
    };
    let cam = orbit(0.30, 1.0, 1.75, [0.34, -0.18, 0.16]);
    let len = show_s + t2 + close_s;
    for t in times(len, 1.2) {
        let mut s = RenderScene::new();
        scene::stage(&mut s);
        for b in &table {
            scene::obstacle(&mut s, v(b.min_m), v(b.max_m), [0.30, 0.22, 0.16]);
        }
        scene::obstacle(
            &mut s,
            v(centre - size / 2.0 + 0.004),
            v(centre + size / 2.0 - 0.004),
            [0.75, 0.55, 0.30],
        );
        let pts: Vec<[f64; 3]> = cloud.points.iter().step_by(2).map(|p| v(*p)).collect();
        scene::dots(&mut s, &pts, 0.0025, [0.55, 0.75, 0.95]);
        // candidates appear one by one; then the selected one stays
        let shown = ((t / 0.9) * cands.len() as f64).ceil() as usize;
        let picked = t >= 0.95;
        for (g, ok) in cands.iter().take(shown.min(cands.len())) {
            let is_best = g == &best;
            if picked && !is_best {
                continue;
            }
            let rgb = if is_best && picked {
                LEARNED
            } else if *ok {
                BLUE
            } else {
                HAND
            };
            let h = 0.5 * g.width_m;
            let ends = [
                v(g.center_m - g.closing_axis * h),
                v(g.center_m + g.closing_axis * h),
            ];
            scene::dots(
                &mut s,
                &ends,
                if is_best && picked { 0.009 } else { 0.006 },
                rgb,
            );
        }
        if picked {
            let approach: Vec<[f64; 3]> = (0..=10)
                .map(|k| v(pre + (best.center_m - pre) * (f64::from(k) / 10.0)))
                .collect();
            scene::dots(&mut s, &approach, 0.004, LEARNED);
        }
        let opening = if t > show_s + t2 {
            0.085 - (0.085 - best.width_m) * ((t - show_s - t2) / close_s).min(1.0)
        } else {
            0.085
        };
        let q = q_at(t);
        scene::arm(
            &mut s,
            &pose(&arm, &q),
            LEARNED,
            opening,
            Some(v(arm.end_effector(&q).matrix3.x_axis)),
        );
        let status = if t < 0.95 {
            format!(
                "{} antipodal candidates · friction + learned score",
                cands.len()
            )
        } else if t < show_s {
            format!(
                "selected · {n_ok} reachable by IK · width {:.0} mm",
                best.width_m * 1000.0
            )
        } else if t < show_s + t1 {
            "reaching the pre-grasp (planned around the table and the object)".to_owned()
        } else if t < show_s + t2 {
            "approach along the grasp axis".to_owned()
        } else {
            format!(
                "grasp reached · jaws close to {:.0} mm",
                best.width_m * 1000.0
            )
        };
        // close-up on the jaws once the grasp is reached
        let close = orbit(0.30, 1.05, 0.62, v(best.center_m + DVec3::Z * 0.04));
        let cam_now = if t >= show_s + t2 { &close } else { &cam };
        ctx.single(
            &s,
            cam_now,
            4,
            (
                "Antipodal grasp",
                "sampled on the point cloud, scored, certified by IK, then reached",
                hud::LEARNED,
            ),
            (&status, hud::FG),
            None,
        );
    }
}
