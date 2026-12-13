//! The README hero: the classical sweep and the learned route side by side.

use std::fs;
use std::path::Path;

use image::RgbImage;
use rne_render::RenderScene;
use serde_json::Value;

use crate::hud::{self, Fonts, Status};
use crate::render::{orbit, Renderer};
use crate::scene::{self, ArmPose, CLASSICAL, HAND, LEARNED};

pub(crate) const FPS: f64 = 25.0;
const HOLD_S: f64 = 1.6;
/// When the example's hand forecast starts to withdraw (s).
pub(crate) const HAND_LEAVES_S: f64 = 2.0;

/// One instant of the split view.
pub(crate) struct SplitFrame<'a> {
    pub(crate) t: f64,
    pub(crate) hand: [f64; 3],
    pub(crate) arms: [&'a ArmPose; 2],
    pub(crate) trails: [&'a [[f64; 3]]; 2],
    pub(crate) statuses: [Status; 2],
}

pub(crate) fn panels(direct_end_s: f64, selected_end_s: f64) -> [hud::Panel; 2] {
    [
        hud::Panel {
            title: "Classical sweep",
            subtitle: "waits for the hand to leave",
            row_label: "classical",
            color: hud::CLASSICAL,
            arrival_s: direct_end_s,
        },
        hud::Panel {
            title: "Learned via-point · certified",
            subtitle: "swings under the hand's forecast",
            row_label: "learned",
            color: hud::LEARNED,
            arrival_s: selected_end_s,
        },
    ]
}

/// Renders both panels and the overlay.
pub(crate) fn split_frame(
    renderer: &mut Renderer,
    fonts: &Fonts,
    panels: &[hud::Panel; 2],
    hand_start: [f64; 3],
    f: &SplitFrame<'_>,
    sim_end_s: f64,
) -> RgbImage {
    let cam = orbit(0.35, 0.74, 2.7, [0.40, -0.02, -0.10]);
    let forecast: Vec<[f64; 3]> = (0..=16)
        .map(|k| {
            [
                hand_start[0],
                hand_start[1],
                hand_start[2] + 0.05 * f64::from(k),
            ]
        })
        .collect();
    let images = [0, 1].map(|p| {
        let mut s = RenderScene::new();
        scene::stage(&mut s);
        scene::dots(&mut s, &forecast, 0.007, HAND);
        scene::hand(&mut s, f.hand);
        scene::arm(&mut s, f.arms[p], [CLASSICAL, LEARNED][p], 0.044, None);
        scene::dots(&mut s, f.trails[p], 0.008, [CLASSICAL, LEARNED][p]);
        renderer.render(&s, hud::PANEL_W, hud::PANEL_H, &cam)
    });
    hud::compose(
        fonts,
        panels,
        [&images[0], &images[1]],
        f.statuses,
        f.t,
        sim_end_s,
        HAND_LEAVES_S,
    )
}

struct TraceFrame {
    t: f64,
    hand: [f64; 3],
    arms: [ArmPose; 2],
}

fn parse(path: &Path) -> (Value, Vec<TraceFrame>) {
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
            TraceFrame {
                t: v["t"].as_f64().unwrap(),
                hand: v3(&v["hand"], 0),
                arms: [arm(&v["direct"]), arm(&v["selected"])],
            }
        })
        .collect();
    (meta, frames)
}

/// `hero TRACE OUT.gif`: renders the example's trace.
pub(crate) fn run(trace: &Path, out: &Path) {
    let (meta, frames) = parse(trace);
    let sim_end = frames.last().unwrap().t;
    let mut times: Vec<f64> = (0..)
        .map(|i| f64::from(i) / FPS)
        .take_while(|t| *t <= sim_end + 1e-9)
        .collect();
    times.extend(std::iter::repeat_n(sim_end, (HOLD_S * FPS) as usize));
    let at = |t: f64| &frames[((t / 0.02).round() as usize).min(frames.len() - 1)];
    let arrival = |k: &str| meta[k].as_f64().expect("trace meta");
    let panels = panels(arrival("direct_end_s"), arrival("selected_end_s"));

    let mut renderer = Renderer::new();
    let fonts = Fonts::load();
    let mut composed = Vec::with_capacity(times.len());
    for (k, t) in times.iter().enumerate() {
        let f = at(*t);
        let trails: [Vec<[f64; 3]>; 2] = [0, 1].map(|p| {
            (0..)
                .map(|i| f64::from(i) * 0.02)
                .take_while(|s| *s <= *t + 1e-9)
                .map(|s| at(s).arms[p][6].0)
                .collect()
        });
        let statuses = [0, 1].map(|p| {
            if *t >= panels[p].arrival_s {
                Status::Arrived
            } else if *t > 0.1 && f.arms[p] == at(t - 0.06).arms[p] {
                Status::Waiting
            } else {
                Status::Moving
            }
        });
        let sf = SplitFrame {
            t: *t,
            hand: f.hand,
            arms: [&f.arms[0], &f.arms[1]],
            trails: [&trails[0], &trails[1]],
            statuses,
        };
        composed.push(split_frame(
            &mut renderer,
            &fonts,
            &panels,
            frames[0].hand,
            &sf,
            sim_end,
        ));
        if k % 20 == 0 {
            eprintln!("frame {k}/{}", times.len());
        }
    }
    crate::finish(out, &composed);
}
