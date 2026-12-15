//! `hero probe OUT.gif`: reactive against active grasping, side by side.
//!
//! Both arms face the same misplaced bar with the same hidden heavy end
//! and start from the same belief. The left one grasps where success is
//! likeliest and learns only from its failures. The right one runs
//! `ObjectBelief::choose_action`: it touches the bar and hefts it, each
//! probe chosen for how much it is expected to raise the chance of a good
//! grasp, and grasps once that chance is high. Every reading is
//! `action_reading` on the hidden true state.

use glam::DVec3;
use image::RgbImage;
use robot_manipulation::{
    action_reading, state_after, ActivePolicy, GraspOutcome, ManipAction, ObjectBelief,
    ObjectState, Reading, TopDownGrasp,
};

use super::{
    across_spread, cm, grasp_attempt, ik, lifted, pct, pivoting, reactive, resting, scene_of,
    setup, tool_pose, Film, Setup, HIT, LEARNED_RGB, MISS, TORQUE_NOISE_NM,
};
use crate::hero::FPS;
use crate::hud::{self, Fonts};
use crate::render::{orbit, Renderer};

/// Height of the fingertips above the bar's top between probes (m).
const HOVER_M: f64 = 0.05;
/// How far a heft raises the bar (m).
const HEFT_M: f64 = 0.02;

/// The current tool position and yaw.
fn tool_now(film: &Film) -> (DVec3, f64) {
    let t = film.arm.end_effector(&film.q);
    let x = t.matrix3.x_axis;
    (t.translation, x.y.atan2(x.x))
}

/// A straight tool move to `(x, y, z)` at `yaw` over `secs`.
fn glide(film: &mut Film, x: f64, y: f64, yaw: f64, z: f64, secs: f64) {
    let (p0, yaw0) = tool_now(film);
    // the jaws are symmetric: turn the short way
    let mut dyaw = (yaw - yaw0).rem_euclid(std::f64::consts::PI);
    if dyaw > std::f64::consts::FRAC_PI_2 {
        dyaw -= std::f64::consts::PI;
    }
    let p1 = DVec3::new(x, y, z);
    let n = (secs * FPS).ceil() as usize;
    for i in 1..=n {
        let s = i as f64 / n as f64;
        let s = 0.5 - 0.5 * (std::f64::consts::PI * s).cos();
        let p = p0.lerp(p1, s);
        let g = TopDownGrasp {
            x_m: p.x,
            y_m: p.y,
            yaw_rad: yaw0 + dyaw * s,
        };
        film.q = ik(&film.arm, &tool_pose(&g, p.z), &film.q);
        film.push();
    }
}

/// Straight up to tool height `z`, if below it.
fn rise(film: &mut Film, z: f64) {
    let (p, yaw) = tool_now(film);
    if p.z < z - 1e-3 {
        glide(film, p.x, p.y, yaw, z, 0.5);
    }
}

/// Moves to hover over `(x, y)`: a planned transit from far away, a short
/// glide from a probe nearby.
fn approach(film: &mut Film, setup: &Setup, belief: &ObjectBelief, x: f64, y: f64, yaw: f64) {
    let hover = setup.object.top_z_m() + HOVER_M;
    let (p, _) = tool_now(film);
    if p.z > hover + 0.02 {
        let g = TopDownGrasp {
            x_m: x,
            y_m: y,
            yaw_rad: yaw,
        };
        let high = setup.zc + super::PREGRASP_M;
        let goal = ik(&film.arm, &tool_pose(&g, high), &film.q);
        let obstacles = film.obstacles(belief, &setup.table);
        film.transit(&goal, &obstacles);
        film.vertical(&g, high, hover, 0.5, |_, _| true);
    } else {
        let d = DVec3::new(x - p.x, y - p.y, 0.0).length();
        glide(film, x, y, yaw, hover, 0.35 + 2.5 * d);
    }
}

fn touch(
    film: &mut Film,
    setup: &Setup,
    belief: &mut ObjectBelief,
    truth: &ObjectState,
    action: &ManipAction,
    policy: &ActivePolicy,
) {
    let ManipAction::Touch { x_m, y_m } = *action else {
        unreachable!()
    };
    let top = setup.object.top_z_m();
    let yaw = belief.mean().yaw_rad;
    if film.opening > 0.0 {
        film.jaws(0.0, 0.3, |_, _| {});
    }
    approach(film, setup, belief, x_m, y_m, yaw);
    let reading = action_reading(&setup.object, &setup.gripper, truth, action);
    let over = reading == Reading::Touched(true);
    let g = TopDownGrasp {
        x_m,
        y_m,
        yaw_rad: yaw,
    };
    let bottom = top - 0.035;
    film.vertical(&g, top + HOVER_M, bottom, 0.6, |_, z| !(over && z <= top));
    let before = across_spread(belief);
    if over {
        film.contacts.push((DVec3::new(x_m, y_m, top), HIT));
        film.say("touch · contact: the bar is here", hud::HAND);
    } else {
        film.contacts
            .push((DVec3::new(x_m, y_m, setup.object.base_z_m + 0.002), MISS));
        film.say("touch · nothing: the bar is not here", hud::FG);
    }
    film.probes += 1;
    film.hold(0.5);
    belief.observe_action(action, &reading, policy.touch_sigma_m, policy.torque_sigma_nm);
    film.snap(belief);
    film.say(
        format!(
            "learned · across ±{} → ±{}",
            cm(before),
            cm(across_spread(belief))
        ),
        LEARNED_RGB,
    );
    let (p, _) = tool_now(film);
    film.vertical(&g, p.z, top + HOVER_M, 0.4, |_, _| true);
    film.hold(0.3);
}

#[allow(clippy::too_many_arguments)]
fn heft(
    film: &mut Film,
    setup: &Setup,
    belief: &mut ObjectBelief,
    truth: &mut ObjectState,
    g: &TopDownGrasp,
    policy: &ActivePolicy,
    rng: &mut robot_foresight::SplitMix64,
) {
    let (object, gripper, zc) = (setup.object, setup.gripper, setup.zc);
    let top = object.top_z_m();
    if film.opening < gripper.opening_m {
        film.jaws(gripper.opening_m, 0.3, |_, _| {});
    }
    approach(film, setup, belief, g.x_m, g.y_m, g.yaw_rad);
    let action = ManipAction::Heft(*g);
    let Reading::Grasped(outcome) = action_reading(&object, &gripper, truth, &action) else {
        unreachable!()
    };
    film.probes += 1;
    match outcome {
        GraspOutcome::LandsOnTop(_) | GraspOutcome::Misses => {
            let tips = g.fingertips(&gripper, top);
            let landed = |i: usize| outcome == GraspOutcome::LandsOnTop(i);
            film.vertical(g, top + HOVER_M, zc, 0.6, |_, z| {
                !((landed(0) || landed(1)) && z <= top)
            });
            for (i, t) in tips.iter().enumerate() {
                film.contacts.push(if landed(i) {
                    (*t, HIT)
                } else {
                    (DVec3::new(t.x, t.y, object.base_z_m + 0.002), MISS)
                });
            }
            film.say("heft · the jaws did not fit around it", hud::HAND);
            film.hold(0.6);
            belief.observe_action(
                &action,
                &Reading::Grasped(outcome),
                policy.touch_sigma_m,
                policy.torque_sigma_nm,
            );
        }
        GraspOutcome::Slips { torque_nm } | GraspOutcome::Holds { torque_nm } => {
            film.vertical(g, top + HOVER_M, zc, 0.6, |_, _| true);
            let (from, to) = (*truth, super::aligned_by_jaws(truth, g));
            film.say("heft · close the jaws, lift 2 cm", hud::BLUE);
            film.jaws(object.size_m.x, 0.4, |f, s| {
                let k = ((s - 0.4) / 0.6).clamp(0.0, 1.0);
                f.bar = resting(&f.object, &super::lerp_state(&from, &to, k));
            });
            *truth = to;
            let t = *truth;
            let holds = outcome.holds();
            let carry = |f: &mut Film, z: f64| {
                f.bar = if holds {
                    lifted(&f.object, &t, z - zc)
                } else {
                    pivoting(&f.object, &t, g, zc, z - zc).0
                };
                true
            };
            film.vertical(g, zc, zc + HEFT_M, 0.5, carry);
            let measured = torque_nm + TORQUE_NOISE_NM * (2.0 * rng.next_f64() - 1.0);
            film.say(
                format!("heft · wrist torque {measured:.2} N·m"),
                hud::BLUE,
            );
            film.hold(0.7);
            belief.observe_action(
                &action,
                &Reading::Grasped(GraspOutcome::Holds {
                    torque_nm: measured,
                }),
                policy.touch_sigma_m,
                policy.torque_sigma_nm,
            );
            let grasp_pt = DVec3::new(g.x_m, g.y_m, 0.0);
            film.snap(belief);
            film.say(
                format!(
                    "learned · weight {} from the grip",
                    cm(belief.mean_com_point(0.0).distance(grasp_pt))
                ),
                LEARNED_RGB,
            );
            film.vertical(g, zc + HEFT_M, zc, 0.5, carry);
            film.bar = resting(&object, truth);
            film.jaws(gripper.opening_m, 0.3, |_, _| {});
            *truth = state_after(truth, &action, &Reading::Grasped(outcome));
        }
    }
    film.snap(belief);
    let (p, _) = tool_now(film);
    film.vertical(g, p.z, top + HOVER_M, 0.4, |_, _| true);
    film.hold(0.3);
}

/// The active policy: probe until a grasp is likely enough, then grasp.
fn active(setup: &Setup, intro: impl Fn(&mut Film)) -> Film {
    let mut film = Film::new(setup);
    intro(&mut film);
    let (mut belief, mut truth) = (setup.belief.clone(), setup.truth);
    let mut rng = robot_foresight::SplitMix64::new(3);
    let mut grasps = 0;
    for step in 0..14 {
        let choice = belief.choose_action(&ActivePolicy {
            seed: step,
            ..ActivePolicy::default()
        });
        let policy = ActivePolicy::default();
        eprintln!("active {step}: {choice:?}");
        match choice.action {
            ManipAction::Touch { .. } => {
                film.say(
                    format!(
                        "P(lift) {} · a touch here → {}",
                        pct(choice.grasp_probability),
                        pct(choice.expected_probability)
                    ),
                    hud::BLUE,
                );
                film.hold(0.6);
                touch(&mut film, setup, &mut belief, &truth, &choice.action, &policy);
            }
            ManipAction::Heft(g) => {
                film.say(
                    format!(
                        "P(lift) {} · a heft here → {}",
                        pct(choice.grasp_probability),
                        pct(choice.expected_probability)
                    ),
                    hud::BLUE,
                );
                film.hold(0.6);
                heft(&mut film, setup, &mut belief, &mut truth, &g, &policy, &mut rng);
            }
            ManipAction::Grasp(g) => {
                grasps += 1;
                film.attempt = grasps;
                film.say(
                    format!(
                        "P(lift) {} · sure enough: grasp",
                        pct(choice.grasp_probability)
                    ),
                    LEARNED_RGB,
                );
                film.hold(0.8);
                if film.opening < setup.gripper.opening_m {
                    film.jaws(setup.gripper.opening_m, 0.3, |_, _| {});
                }
                rise(&mut film, setup.zc + super::PREGRASP_M);
                if grasp_attempt(
                    &mut film,
                    setup,
                    &mut belief,
                    &mut truth,
                    &g,
                    &mut rng,
                    &format!("grasp {grasps}"),
                ) {
                    film.say(
                        format!(
                            "lifted · {} probes, {} failed grasps",
                            film.probes, film.failed
                        ),
                        LEARNED_RGB,
                    );
                    break;
                }
            }
        }
    }
    film
}

pub(crate) fn run(out: &std::path::Path) {
    let setup = setup();
    let intro = |film: &mut Film| {
        film.say(
            format!(
                "camera: ±{} · weight unknown",
                cm(setup.belief.position_spread_m())
            ),
            hud::FG,
        );
        film.hold(1.6);
    };
    let mut films = [reactive(&setup, intro), active(&setup, intro)];
    let len = films.iter().map(|f| f.frames.len()).max().unwrap() + (2.5 * FPS) as usize;
    for f in &mut films {
        while f.frames.len() < len {
            f.push();
        }
    }
    let end_s = len as f64 / FPS;
    let panels = [
        hud::Panel {
            title: "Reactive",
            subtitle: "grasp · fail · learn from it · retry",
            row_label: "reactive",
            color: hud::CLASSICAL,
            arrival_s: films[0].lifted_s.unwrap_or(end_s),
        },
        hud::Panel {
            title: "Active",
            subtitle: "touch · heft · grasp once it is sure",
            row_label: "active",
            color: hud::LEARNED,
            arrival_s: films[1].lifted_s.unwrap_or(end_s),
        },
    ];
    let cam_v: Vec<f64> = std::env::var("HERO_CAM")
        .unwrap_or_else(|_| "-0.8,1.1,1.3".into())
        .split(',')
        .map(|x| x.parse().expect("HERO_CAM=yaw,pitch,dist"))
        .collect();
    let cam = orbit(cam_v[0], cam_v[1], cam_v[2], [0.47, -0.21, -0.23]);
    let every: usize = std::env::var("HERO_EVERY")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1);
    let only: Option<usize> = std::env::var("HERO_ONLY").ok().and_then(|s| s.parse().ok());
    let mut renderer = Renderer::new();
    let fonts = Fonts::load();
    let s = summary();
    let mut frames: Vec<RgbImage> = vec![
        hud::title_card(
            &fonts,
            "Active manipulation",
            &[
                "same bar, same hidden heavy end, same starting belief",
                "left learns from failed grasps · right touches and hefts first",
            ],
        );
        (2.0 * FPS) as usize
    ];
    for k in (0..len).filter(|k| k % every == 0 && only.is_none_or(|o| o == *k)) {
        let imgs = [0, 1].map(|p| {
            let f = &films[p].frames[k];
            renderer.render(
                &scene_of(&films[p], f, &setup.table),
                hud::PANEL_W,
                hud::PANEL_H,
                &cam,
            )
        });
        let labels = [0, 1].map(|p| {
            let f = &films[p].frames[k];
            (f.status.clone(), f.color)
        });
        let t = k as f64 / FPS;
        let mut frame = hud::compose_split(
            &fonts,
            &panels,
            [&imgs[0], &imgs[1]],
            &labels,
            17.0,
            t,
            end_s,
            None,
        );
        for (p, film) in films.iter().enumerate() {
            let (failed, probes) = counts(film, k);
            let color = if failed > 0 { hud::HAND } else { hud::MUTED };
            hud::panel_note(
                &mut frame,
                &fonts,
                p,
                color,
                &format!("failed grasps {failed} · probes {probes}"),
            );
        }
        if only.is_some() {
            frame.save(out.with_extension("frame.png")).expect("write frame");
        }
        frames.push(frame);
        if k % 50 == 0 {
            eprintln!("frame {k}/{len}");
        }
    }
    let lines: Vec<&str> = s.iter().map(String::as_str).collect();
    frames.extend(std::iter::repeat_n(
        hud::title_card(&fonts, "200 random bars", &lines),
        (4.0 * FPS) as usize,
    ));
    crate::finish(out, &frames);
}

/// Failed grasps and probes so far at frame `k`.
fn counts(film: &Film, k: usize) -> (usize, usize) {
    film.frames[k].tally
}

/// The closing card: `cargo run --release --example active_probe`.
fn summary() -> Vec<String> {
    vec![
        "active: lifted on the first grasp 94.5% · 0.12 failed grasps · 3.3 probes".into(),
        "reactive: lifted on the first grasp 18% · 1.19 failed grasps · no probes".into(),
        "lifted within 12 actions: reactive 200/200, active 199/200 · actions per bar 2.2 vs 4.4".into(),
        "cargo run --release --example active_probe".into(),
    ]
}
