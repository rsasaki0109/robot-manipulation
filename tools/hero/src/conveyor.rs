//! `hero conveyor OUT.gif`: the conveyor pick, stop-look-plan-move against
//! perceiving, re-planning and servoing at once. Both panels run
//! `run_episode` on the same scene, seed and camera noise.

use glam::DVec3;
use image::Rgb;
use rne_render::RenderScene;
use robot_manipulation::{
    run_episode, Architecture, Episode, EpisodeSample, Phase, ReactiveConfig, SerialChain,
};

use crate::hero::FPS;
use crate::hud::{self, Fonts};
use crate::montage::{chain, pose, v};
use crate::render::{orbit, Renderer};
use crate::scene::{self, CLASSICAL, LEARNED};

/// A seed where stop-and-go misses once; see the README for all 50.
const SEED: u64 = 5;
const WOBBLE: f64 = 0.15;
const HOLD_S: f64 = 2.0;

const FRAME_DOT: [f32; 3] = [0.35, 0.65, 1.0];
const UNUSED_DOT: [f32; 3] = [0.30, 0.32, 0.36];
const BOX: [f32; 3] = [0.80, 0.62, 0.36];

fn status(e: &Episode, s: &EpisodeSample) -> (String, Rgb<u8>) {
    let streaming = matches!(e.architecture, Architecture::Streaming { .. });
    let missed = e.failures.iter().any(|f| f.t_s <= s.t_s);
    match s.phase {
        Phase::Done | Phase::Lifting => (
            format!("grasped  {:.2} s", e.grasped_s.unwrap_or(s.t_s)),
            if streaming {
                hud::LEARNED
            } else {
                hud::CLASSICAL
            },
        ),
        Phase::Recovering => ("missed · lift and start over".to_owned(), hud::HAND),
        Phase::Waiting => ("first frame in flight".to_owned(), hud::FG),
        Phase::Looking => (
            if missed {
                "stopped · looking again"
            } else {
                "stopped · looking"
            }
            .to_owned(),
            hud::FG,
        ),
        Phase::Approaching if streaming => ("tracking · re-planning at 50 Hz".to_owned(), hud::FG),
        Phase::Approaching => ("moving on a plan · eyes closed".to_owned(), hud::FG),
        Phase::Descending if streaming => ("estimate sharp · descending".to_owned(), hud::FG),
        Phase::Descending => ("descending onto the prediction".to_owned(), hud::FG),
        Phase::Closing => ("closing".to_owned(), hud::FG),
        Phase::TimedOut => ("out of time".to_owned(), hud::HAND),
    }
}

fn belt(s: &mut RenderScene, cfg: &ReactiveConfig) {
    let o = cfg.conveyor.object;
    let x = cfg.conveyor.start_xy_m[0];
    let top = o.base_z_m;
    scene::obstacle(
        s,
        [x - 0.09, -0.75, top - 0.05],
        [x + 0.09, 0.55, top],
        [0.10, 0.11, 0.12],
    );
    // the frame under the belt
    for y in [-0.65, 0.45] {
        scene::obstacle(
            s,
            [x - 0.08, y - 0.02, -0.80],
            [x + 0.08, y + 0.02, top - 0.05],
            [0.22, 0.24, 0.27],
        );
    }
}

/// Slats that scroll with the belt.
fn slats(s: &mut RenderScene, cfg: &ReactiveConfig, t: f64) {
    let o = cfg.conveyor.object;
    let x = cfg.conveyor.start_xy_m[0];
    let travelled = cfg.conveyor.state_at(t).y_m - cfg.conveyor.start_xy_m[1];
    let shift = travelled.rem_euclid(0.08);
    let mut y = -0.75 + shift;
    while y < 0.55 {
        scene::obstacle(
            s,
            [x - 0.089, y, o.base_z_m - 0.001],
            [x + 0.089, y + 0.006, o.base_z_m + 0.0015],
            [0.20, 0.21, 0.23],
        );
        y += 0.08;
    }
}

fn panel(
    renderer: &mut Renderer,
    chain: &SerialChain,
    cfg: &ReactiveConfig,
    e: &Episode,
    t: f64,
    accent: [f32; 3],
    cam: &rne_render_wgpu::CameraOrbit,
) -> image::RgbaImage {
    let s_now = sample(e, t);
    let mut s = RenderScene::new();
    scene::stage(&mut s);
    belt(&mut s, cfg);
    slats(&mut s, cfg, t);
    let size = cfg.conveyor.object.size_m;
    let c = s_now.object_m;
    scene::obstacle(&mut s, v(c - size * 0.5), v(c + size * 0.5), BOX);
    // camera frames as they reach the estimator, fading over 0.4 s
    let top = cfg.conveyor.object.top_z_m() + 0.004;
    for f in e
        .frames
        .iter()
        .filter(|f| f.arrived_s <= s_now.t_s && f.arrived_s > s_now.t_s - 0.4)
    {
        let p = DVec3::new(f.measured_m.x, f.measured_m.y, top);
        let rgb = if f.used { FRAME_DOT } else { UNUSED_DOT };
        scene::dots(&mut s, &[v(p)], 0.004, rgb);
    }
    // the estimate the planner acts on, and the path it intends
    if let Some(est) = s_now.estimate_m {
        let ring: Vec<[f64; 3]> = (0..16)
            .map(|k| {
                let a = std::f64::consts::TAU * f64::from(k) / 16.0;
                v(DVec3::new(
                    est.x + 0.035 * a.cos(),
                    est.y + 0.035 * a.sin(),
                    top + 0.002,
                ))
            })
            .collect();
        scene::dots(&mut s, &ring, 0.003, FRAME_DOT);
    }
    let plan: Vec<[f64; 3]> = s_now.plan_m.iter().map(|p| v(*p)).collect();
    scene::dots(&mut s, &plan, 0.004, accent);
    let q = &s_now.q;
    scene::arm(
        &mut s,
        &pose(chain, q),
        accent,
        s_now.opening_m,
        Some(v(chain.end_effector(q).matrix3.x_axis)),
    );
    renderer.render(&s, hud::PANEL_W, hud::PANEL_H, cam)
}

fn sample(e: &Episode, t: f64) -> &EpisodeSample {
    let i = e.samples.partition_point(|s| s.t_s <= t + 1e-9);
    &e.samples[i.saturating_sub(1)]
}

/// Grasped count and median grasp time over `seeds` runs.
fn stats(arm: &SerialChain, arch: Architecture, wobble: f64, seeds: u64) -> (usize, f64) {
    let mut times: Vec<f64> = (0..seeds)
        .filter_map(|seed| {
            let cfg = ReactiveConfig::conveyor_demo(arm, wobble, seed);
            run_episode(arm, &cfg, arch, seed).grasped_s
        })
        .collect();
    times.sort_by(f64::total_cmp);
    let median = times.get(times.len() / 2).copied().unwrap_or(f64::NAN);
    (times.len(), median)
}

pub(crate) fn run(out: &std::path::Path) {
    let arm = chain();
    let cfg = ReactiveConfig::conveyor_demo(&arm, WOBBLE, SEED);
    let archs = [
        Architecture::StopAndGo { look_s: 0.5 },
        Architecture::Streaming {
            descend_sigma_m: 0.004,
        },
    ];
    let eps = archs.map(|a| run_episode(&arm, &cfg, a, SEED));
    for e in &eps {
        eprintln!(
            "{:?}: grasped {:?} after {} failures",
            e.architecture,
            e.grasped_s,
            e.failures.len()
        );
    }
    let end = eps
        .iter()
        .map(|e| e.samples.last().expect("samples").t_s)
        .fold(0.0, f64::max);
    let panels = [
        hud::Panel {
            title: "Stop · look · plan · move",
            subtitle: "looks 0.5 s while stopped, then runs its plan blind",
            row_label: "stop-and-go",
            color: hud::CLASSICAL,
            arrival_s: eps[0].grasped_s.unwrap_or(end),
        },
        hud::Panel {
            title: "Perceive · re-plan · servo at once",
            subtitle: "camera 30 Hz · MPC 50 Hz · servo 500 Hz",
            row_label: "streaming",
            color: hud::LEARNED,
            arrival_s: eps[1].grasped_s.unwrap_or(end),
        },
    ];
    let cam_v: Vec<f64> = std::env::var("HERO_CAM")
        .unwrap_or_else(|_| "0.4,0.95,1.8".into())
        .split(',')
        .map(|x| x.parse().expect("HERO_CAM=yaw,pitch,dist"))
        .collect();
    let cam = orbit(cam_v[0], cam_v[1], cam_v[2], [0.45, -0.12, -0.18]);
    // HERO_EVERY=n renders every n-th frame only (for iterating on the look).
    let every: usize = std::env::var("HERO_EVERY")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1);

    let mut renderer = Renderer::new();
    let fonts = Fonts::load();
    let mut frames = vec![
        hud::title_card(
            &fonts,
            "Moving while perceiving",
            &[
                "pick a box off a belt whose speed wobbles ±15 %",
                "same camera, filter, limits and servo: only the architecture differs",
            ],
        );
        (1.8 * FPS) as usize
    ];
    let n = (end * FPS).ceil() as usize;
    let mut times: Vec<f64> = (0..=n).map(|i| (i as f64 / FPS).min(end)).collect();
    times.extend(std::iter::repeat_n(end, (HOLD_S * FPS) as usize));
    for (k, t) in times.iter().enumerate() {
        if k % every != 0 {
            continue;
        }
        let imgs = [0, 1].map(|p| {
            panel(
                &mut renderer,
                &arm,
                &cfg,
                &eps[p],
                *t,
                [CLASSICAL, LEARNED][p],
                &cam,
            )
        });
        let labels = [0, 1].map(|p| status(&eps[p], sample(&eps[p], *t)));
        frames.push(hud::compose_split(
            &fonts,
            &panels,
            [&imgs[0], &imgs[1]],
            &labels,
            18.0,
            *t,
            end,
            None,
        ));
        if k % 25 == 0 {
            eprintln!("frame {k}/{}", times.len());
        }
    }
    // what one seed cannot show: all fifty
    let seeds = 50;
    let line = |name: &str, arch, wobble| {
        let (n, median) = stats(&arm, arch, wobble, seeds);
        format!("{name}: {n}/{seeds} grasped · median {median:.2} s")
    };
    let streaming = archs[1];
    let lines = [
        line("perceive · re-plan · servo at once", streaming, WOBBLE),
        line("stop-and-go, look 0.5 s", archs[0], WOBBLE),
        line(
            "stop-and-go, look 1.0 s",
            Architecture::StopAndGo { look_s: 1.0 },
            WOBBLE,
        ),
        format!(
            "steady belt · {} · {}",
            line(
                "stop-and-go 1.0 s",
                Architecture::StopAndGo { look_s: 1.0 },
                0.0
            ),
            line("streaming", streaming, 0.0)
        ),
    ];
    let refs: Vec<&str> = lines.iter().map(String::as_str).collect();
    let card = hud::title_card(&fonts, "50 seeds, belt ±15 %", &refs);
    frames.extend(std::iter::repeat_n(card, (3.5 * FPS) as usize));
    crate::finish(out, &frames);
}
