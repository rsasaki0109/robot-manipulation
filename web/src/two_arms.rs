//! The Two arms tab: both Pandas, facing each other across one table,
//! planned together ([`DualArmPlanner`]): every free motion is one motion
//! of both arms, clear of the table, of each arm itself and of the other
//! arm along all of it.
//!
//! - `dual_random`: a goal for both hands above the table, the pair clear.
//! - `dual_plan`: both arms from where they are to their goals.
//! - `dual_handover`: arm 1 picks a bar, brings it to the middle, arm 2
//!   takes it from beside its hand and sets it down on its side.
//! - `dual_carry`: both arms grasp one long box at its ends, lift it,
//!   carry it across turning it, and set it down: the hands follow the
//!   box, so they keep its length between them all the way.

use super::*;
use robot_manipulation::{DualArmPath, DualArmPlanner, DualArmProblem};

/// The table both arms work over (m): between the bases, which stand
/// past its ends.
const TABLE: ([f64; 3], [f64; 3]) = ([0.3, -0.55, -0.05], [0.89, 0.55, 0.0]);
/// The gap (m) the two arms keep between their collision capsules.
const ARM_MARGIN_M: f64 = 0.02;
/// Height (m) above a grasp the hand comes in from and leaves to.
const ABOVE_M: f64 = 0.12;

pub(super) fn handle(cmd: &str, req: &Value) -> Option<Res<Value>> {
    Some(match cmd {
        "dual_init" => {
            Ok(json!({ "table": { "min": TABLE.0, "max": TABLE.1 }, "margin_m": ARM_MARGIN_M }))
        }
        "dual_random" => dual_random(req),
        "dual_plan" => dual_plan(req),
        "dual_handover" => dual_handover(req),
        "dual_carry" => dual_carry(req),
        _ => return None,
    })
}

fn table() -> Aabb {
    bx(TABLE.0, TABLE.1)
}

fn scene(req: &Value) -> Res<Vec<Aabb>> {
    let mut s = if req["boxes"].is_null() {
        vec![]
    } else {
        boxes(&req["boxes"])?
    };
    s.push(table());
    Ok(s)
}

fn arms() -> [Arc<SerialChain>; 2] {
    [arm(), arm2()]
}

fn both(req: &Value, key: &str) -> Res<[Vec<f64>; 2]> {
    let v = &req[key];
    Ok([joints(&v[0], &arm())?, joints(&v[1], &arm2())?])
}

fn problem(scene: &[Aabb], from: &[Vec<f64>; 2], to: &[Vec<f64>; 2]) -> DualArmProblem {
    let [a, b] = arms();
    DualArmProblem {
        arms: [
            static_problem(&a, scene, from[0].clone(), to[0].clone()),
            static_problem(&b, scene, from[1].clone(), to[1].clone()),
        ],
        arm_margin_m: ARM_MARGIN_M,
    }
}

/// A posture with the hand down over `p` (world), the base turned toward
/// it: what IK for a top-down grasp keeps near.
fn down_posture(arm: &SerialChain, p: DVec3) -> Vec<f64> {
    let local = arm.base.inverse().transform_point3(p);
    let mut q = HOME.to_vec();
    q[0] = local.y.atan2(local.x);
    q
}

/// IK for the hand straight down at `p` with its jaws closing along
/// `closing_yaw` (or the opposite way, whichever is nearer a natural
/// posture).
fn down_ik(arm: &SerialChain, p: DVec3, closing_yaw: f64, seed: &[f64]) -> Res<Vec<f64>> {
    let near = down_posture(arm, p);
    let a = ik_near(arm, top_down(p, closing_yaw), seed, &near);
    let b = ik_near(
        arm,
        top_down(p, closing_yaw + std::f64::consts::PI),
        seed,
        &near,
    );
    match (a, b) {
        (Ok(a), Ok(b)) => Ok(if dist(&a, &near) <= dist(&b, &near) {
            a
        } else {
            b
        }),
        (Ok(a), Err(_)) | (Err(_), Ok(a)) => Ok(a),
        (Err(e), Err(_)) => Err(e),
    }
}

/// One leg of a two-arm motion: both arms' joints every [`DT`], each
/// jaw's opening at its ends, and the object's pose per sample.
struct DualSeg {
    label: String,
    q: [Vec<Vec<f64>>; 2],
    opening: [[f64; 2]; 2],
    object: Option<Vec<[f64; 7]>>,
}

impl DualSeg {
    fn json(&self) -> Value {
        json!({
            "label": self.label,
            "q": self.q[0],
            "q2": self.q[1],
            "opening": self.opening[0],
            "opening2": self.opening[1],
            "object": self.object,
        })
    }

    /// Both arms still while the jaws change, for as long as the Franka
    /// Hand takes.
    fn grip(
        label: &str,
        at: &[Vec<f64>; 2],
        opening: [[f64; 2]; 2],
        object: Option<[f64; 7]>,
    ) -> Self {
        let secs =
            grip_secs(opening[0][0], opening[0][1]).max(grip_secs(opening[1][0], opening[1][1]));
        let n = ((secs / DT).ceil() as usize).max(1);
        Self {
            label: label.into(),
            q: [vec![at[0].clone(); n], vec![at[1].clone(); n]],
            opening,
            object: object.map(|o| vec![o; n]),
        }
    }
}

/// Both arms' samples at a real cell's pace (as [`cell_paced`], both on
/// one clock): the same paths, from rest to rest, every joint within the
/// cell limits and every fingertip within [`TIP_SPEED`].
fn paced(from: &[Vec<f64>; 2], mut seg: DualSeg) -> DualSeg {
    let moving = seg.q[0].iter().any(|q| dist(q, &from[0]) > 1e-9)
        || seg.q[1].iter().any(|q| dist(q, &from[1]) > 1e-9);
    if !moving {
        return seg;
    }
    let [a, b] = arms();
    let mut l = cell_limits();
    l.velocity.iter_mut().for_each(|v| *v *= ONE_ARM_SHARE);
    l.acceleration.iter_mut().for_each(|x| *x *= ONE_ARM_SHARE);
    let p0: Vec<Vec<f64>> = std::iter::once(from[0].clone())
        .chain(seg.q[0].iter().cloned())
        .collect();
    let p1: Vec<Vec<f64>> = std::iter::once(from[1].clone())
        .chain(seg.q[1].iter().cloned())
        .collect();
    let tip = |arm: &SerialChain, p: &[Vec<f64>]| -> Vec<DVec3> {
        p.iter().map(|q| arm.end_effector(q).translation).collect()
    };
    let (t0, t1) = (tip(&a, &p0), tip(&b, &p1));
    let at_least: Vec<f64> = (0..p0.len() - 1)
        .map(|k| {
            t0[k].distance(t0[k + 1]).max(t1[k].distance(t1[k + 1])) / (ONE_ARM_SHARE * TIP_SPEED)
        })
        .collect();
    let t = retime_samples(&[&p0, &p1], &[&l, &l], DT, &at_least);
    if let Some(o) = &seg.object {
        let poses: Vec<Vec<f64>> = std::iter::once(o[0].to_vec())
            .chain(o.iter().map(|p| p.to_vec()))
            .collect();
        seg.object = Some(
            sample_at(&poses, &t, DT)
                .into_iter()
                .map(|p| {
                    let r = DQuat::from_xyzw(p[3], p[4], p[5], p[6]).normalize();
                    [p[0], p[1], p[2], r.x, r.y, r.z, r.w]
                })
                .collect(),
        );
    }
    seg.q = [sample_at(&p0, &t, DT), sample_at(&p1, &t, DT)];
    seg
}

/// A planned motion of both arms, as one leg; with how it was found.
fn planned(
    scene: &[Aabb],
    from: &[Vec<f64>; 2],
    to: &[Vec<f64>; 2],
    seed: u64,
    label: &str,
    opening: [f64; 2],
    held: Option<(usize, DAffine3)>,
) -> Res<(DualSeg, DualArmPath)> {
    let p = problem(scene, from, to);
    let path = DualArmPlanner::default()
        .plan(&p, &mut SplitMix64::new(seed))
        .map_err(|e| e.to_string())?;
    // straight in both arms' joints between vertices, finely sampled,
    // then paced
    let mut q = [Vec::new(), Vec::new()];
    for w in path.path.windows(2) {
        let most = (0..2)
            .flat_map(|i| w[0][i].iter().zip(&w[1][i]).map(|(x, y)| (y - x).abs()))
            .fold(0.0, f64::max);
        let n = (most / 0.02).ceil().max(1.0) as usize;
        for k in 1..=n {
            let u = k as f64 / n as f64;
            for i in 0..2 {
                q[i].push(
                    w[0][i]
                        .iter()
                        .zip(&w[1][i])
                        .map(|(x, y)| x + (y - x) * u)
                        .collect(),
                );
            }
        }
    }
    let object = held.map(|(i, grip)| poses_held(&arms()[i], &q[i], grip));
    let seg = paced(
        from,
        DualSeg {
            label: label.into(),
            q,
            opening: [[opening[0]; 2], [opening[1]; 2]],
            object,
        },
    );
    Ok((seg, path))
}

/// The object's poses while hand `arm` holds it at `grip` (the object in
/// the tool frame).
fn poses_held(arm: &SerialChain, q: &[Vec<f64>], grip: DAffine3) -> Vec<[f64; 7]> {
    q.iter()
        .map(|q| pose7(arm.end_effector(q) * grip))
        .collect()
}

fn pose7(p: DAffine3) -> [f64; 7] {
    let r = DQuat::from_mat3(&p.matrix3).normalize();
    let t = p.translation;
    [t.x, t.y, t.z, r.x, r.y, r.z, r.w]
}

/// Straight tool moves of both hands at once, over the same samples: to
/// `to[i]`, or staying put where `None`.
fn lines(
    from: &[Vec<f64>; 2],
    to: [Option<DAffine3>; 2],
    label: &str,
    opening: [f64; 2],
) -> Res<DualSeg> {
    let [a, b] = arms();
    let secs = 1.0;
    let one = |arm: &SerialChain, q: &[f64], t: Option<DAffine3>| -> Res<Vec<Vec<f64>>> {
        match t {
            Some(t) => tool_line(arm, q, t, secs),
            None => Ok(vec![q.to_vec(); (secs / DT).ceil() as usize]),
        }
    };
    let q = [one(&a, &from[0], to[0])?, one(&b, &from[1], to[1])?];
    Ok(DualSeg {
        label: label.into(),
        q,
        opening: [[opening[0]; 2], [opening[1]; 2]],
        object: None,
    })
}

/// Smallest gap (m) between the arms, and whether every sample keeps clear
/// of the scene and of each arm itself, over a leg's samples.
fn leg_check(scene: &[Aabb], seg: &DualSeg) -> (f64, bool) {
    let n = seg.q[0].len().min(seg.q[1].len());
    if n == 0 {
        return (f64::INFINITY, true);
    }
    let p = problem(
        scene,
        &[seg.q[0][0].clone(), seg.q[1][0].clone()],
        &[seg.q[0][0].clone(), seg.q[1][0].clone()],
    );
    let mut gap = f64::INFINITY;
    let mut clear = true;
    for k in 0..n {
        gap = gap.min(p.arm_gap([&seg.q[0][k], &seg.q[1][k]]));
        clear &= p.arms[0].static_clearance(&seg.q[0][k]) > 0.0
            && p.arms[1].static_clearance(&seg.q[1][k]) > 0.0;
    }
    (gap, clear)
}

/// The scene for legs that touch the table on purpose (grasping and
/// setting down): without the table, whose surface the fingers reach.
fn without_table(scene: &[Aabb]) -> Vec<Aabb> {
    scene.iter().filter(|b| **b != table()).cloned().collect()
}

// ---------------------------------------------------------------- commands

fn dual_random(req: &Value) -> Res<Value> {
    let scene = scene(req)?;
    let from = both(req, "q")?;
    let mut rng = SplitMix64::new(req["seed"].as_u64().unwrap_or(1));
    let [a, b] = arms();
    for _ in 0..400 {
        let pick = |rng: &mut SplitMix64| {
            DVec3::new(
                rng.uniform(0.32, 0.78),
                rng.uniform(-0.45, 0.45),
                rng.uniform(0.08, 0.5),
            )
        };
        let (p1, p2) = (pick(&mut rng), pick(&mut rng));
        let (y1, y2) = (rng.uniform(-1.5, 1.5), rng.uniform(-1.5, 1.5));
        let (Ok(g1), Ok(g2)) = (down_ik(&a, p1, y1, &from[0]), down_ik(&b, p2, y2, &from[1]))
        else {
            continue;
        };
        let goal = [g1, g2];
        let p = problem(&scene, &from, &goal);
        if p.is_clear([&goal[0], &goal[1]], 0.0) {
            return Ok(json!({ "goal": goal, "tool": [p1.to_array(), p2.to_array()] }));
        }
    }
    Err("no clear goal found for both arms".into())
}

fn dual_plan(req: &Value) -> Res<Value> {
    let scene = scene(req)?;
    let from = both(req, "q")?;
    let goal = both(req, "goal")?;
    let seed = req["seed"].as_u64().unwrap_or(1);
    let p = problem(&scene, &from, &goal);
    let straight_touch = !p.arms_stay_apart([&from[0], &from[1]], [&goal[0], &goal[1]], 0.5);
    let (seg, path) = planned(&scene, &from, &goal, seed, "moving", [OPEN_M, OPEN_M], None)?;
    let (gap, clear) = leg_check(&scene, &seg);
    Ok(json!({
        "segments": [seg.json()],
        "info": {
            "proposer": path.proposer,
            "path_rad": path.length_rad(),
            "vertices": path.path.len(),
            "duration_s": seg.q[0].len() as f64 * DT,
            "min_gap_m": gap,
            "clear": clear,
            "straight_touches": straight_touch,
        },
    }))
}

/// Legs of a task, from `from`, each continuing from the last.
struct Task {
    scene: Vec<Aabb>,
    at: [Vec<f64>; 2],
    legs: Vec<DualSeg>,
    seed: u64,
    plans: Vec<String>,
}

impl Task {
    fn push(&mut self, seg: DualSeg) {
        let seg = paced(&self.at, seg);
        if let (Some(a), Some(b)) = (seg.q[0].last(), seg.q[1].last()) {
            self.at = [a.clone(), b.clone()];
        }
        self.legs.push(seg);
    }

    fn plan(
        &mut self,
        to: [Vec<f64>; 2],
        label: &str,
        opening: [f64; 2],
        held: Option<(usize, DAffine3)>,
    ) -> Res<()> {
        self.seed += 1;
        let (seg, path) = planned(&self.scene, &self.at, &to, self.seed, label, opening, held)?;
        self.plans.push(path.proposer.clone());
        self.at = to;
        self.legs.push(seg);
        Ok(())
    }

    fn reply(&self, object: Value) -> Value {
        let mut gap = f64::INFINITY;
        let mut clear = true;
        let free = without_table(&self.scene);
        for l in &self.legs {
            let (g, c) = leg_check(&free, l);
            gap = gap.min(g);
            clear &= c;
        }
        let secs: f64 = self.legs.iter().map(|l| l.q[0].len() as f64 * DT).sum();
        json!({
            "segments": self.legs.iter().map(DualSeg::json).collect::<Vec<_>>(),
            "object": object,
            "info": {
                "duration_s": secs,
                "min_gap_m": gap,
                "clear": clear,
                "plans": self.plans,
            },
        })
    }
}

/// Arm 1 picks a bar lying on its side of the table, brings it to the
/// middle, arm 2 grasps it beside arm 1's hand, arm 1 lets go and backs
/// away, and arm 2 sets it down on its side.
fn dual_handover(req: &Value) -> Res<Value> {
    let scene = scene(req)?;
    let from = both(req, "q")?;
    let [a, b] = arms();
    // the bar: 40 x 3.5 x 3.5 cm, along x (from arm to arm)
    let (len, w) = (0.40, 0.035);
    let start_c = DVec3::new(0.5, -0.28, w / 2.0);
    let meet_c = DVec3::new(0.525, 0.0, 0.30);
    let end_c = DVec3::new(0.6, 0.28, w / 2.0);
    // each hand this far along the bar from its middle, closing across it
    let off = DVec3::new(0.14, 0.0, 0.0);
    let yaw = std::f64::consts::FRAC_PI_2;
    let up = DVec3::new(0.0, 0.0, ABOVE_M);
    let bar = |c: DVec3| DAffine3::from_translation(c);
    let mut t = Task {
        scene: scene.clone(),
        at: from.clone(),
        legs: vec![],
        seed: 40,
        plans: vec![],
    };

    // arm 1 over its grasp; arm 2 stays
    let g1 = start_c - off;
    let q1_above = down_ik(&a, g1 + up, yaw, &from[0])?;
    t.plan(
        [q1_above, from[1].clone()],
        "arm 1 over the bar",
        [OPEN_M, OPEN_M],
        None,
    )?;
    let tool1 = a.end_effector(&t.at[0]);
    let down1 = DAffine3 {
        translation: g1,
        ..tool1
    };
    t.push(lines(
        &t.at,
        [Some(down1), None],
        "arm 1 down to it",
        [OPEN_M, OPEN_M],
    )?);
    let grip1 = a.end_effector(&t.at[0]).inverse() * bar(start_c);
    let held0 = pose7(bar(start_c));
    t.push(DualSeg::grip(
        "arm 1 grasps",
        &t.at.clone(),
        [[OPEN_M, w], [OPEN_M, OPEN_M]],
        Some(held0),
    ));
    let mut lift = lines(
        &t.at,
        [
            Some(DAffine3 {
                translation: g1 + up,
                ..down1
            }),
            None,
        ],
        "lift",
        [w, OPEN_M],
    )?;
    lift.object = Some(poses_held(&a, &lift.q[0], grip1));
    t.push(lift);

    // both to the meeting point: arm 1 with the bar, arm 2 above its side of it
    let q1_meet = down_ik(&a, meet_c - off, yaw, &t.at[0])?;
    let q2_over = down_ik(&b, meet_c + off + up, yaw, &t.at[1])?;
    t.plan(
        [q1_meet, q2_over],
        "both to the middle",
        [w, OPEN_M],
        Some((0, grip1)),
    )?;
    let hold = pose7(a.end_effector(&t.at[0]) * grip1);
    let tool2 = b.end_effector(&t.at[1]);
    let mut d2 = lines(
        &t.at,
        [
            None,
            Some(DAffine3 {
                translation: meet_c + off,
                ..tool2
            }),
        ],
        "arm 2 down beside it",
        [w, OPEN_M],
    )?;
    d2.object = Some(vec![hold; d2.q[0].len()]);
    t.push(d2);
    let bar_now = a.end_effector(&t.at[0]) * grip1;
    let grip2 = b.end_effector(&t.at[1]).inverse() * bar_now;
    t.push(DualSeg::grip(
        "arm 2 grasps",
        &t.at.clone(),
        [[w, w], [OPEN_M, w]],
        Some(hold),
    ));
    t.push(DualSeg::grip(
        "arm 1 lets go",
        &t.at.clone(),
        [[w, OPEN_M], [w, w]],
        Some(hold),
    ));
    let tool1 = a.end_effector(&t.at[0]);
    let mut back = lines(
        &t.at,
        [
            Some(DAffine3 {
                translation: tool1.translation + up,
                ..tool1
            }),
            None,
        ],
        "arm 1 backs off",
        [OPEN_M, w],
    )?;
    back.object = Some(vec![hold; back.q[0].len()]);
    t.push(back);

    // arm 2 carries it to its side, arm 1 home
    let q2_place_above = down_ik(&b, end_c + off + up, yaw, &t.at[1])?;
    t.plan(
        [HOME.to_vec(), q2_place_above],
        "arm 2 carries it over, arm 1 home",
        [OPEN_M, w],
        Some((1, grip2)),
    )?;
    let tool2 = b.end_effector(&t.at[1]);
    let mut d = lines(
        &t.at,
        [
            None,
            Some(DAffine3 {
                translation: tool2.translation - up,
                ..tool2
            }),
        ],
        "set it down",
        [OPEN_M, w],
    )?;
    d.object = Some(poses_held(&b, &d.q[1], grip2));
    t.push(d);
    let rest = pose7(b.end_effector(&t.at[1]) * grip2);
    t.push(DualSeg::grip(
        "let go",
        &t.at.clone(),
        [[OPEN_M, OPEN_M], [w, OPEN_M]],
        Some(rest),
    ));
    let tool2 = b.end_effector(&t.at[1]);
    t.push(lines(
        &t.at,
        [
            None,
            Some(DAffine3 {
                translation: tool2.translation + up,
                ..tool2
            }),
        ],
        "arm 2 up",
        [OPEN_M, OPEN_M],
    )?);
    t.plan(
        [HOME.to_vec(), HOME.to_vec()],
        "both home",
        [OPEN_M, OPEN_M],
        None,
    )?;
    Ok(t.reply(json!({ "size": [len, w, w], "start": pose7(bar(start_c)) })))
}

/// Both arms grasp a long box at its ends, lift it, carry it across while
/// turning it 40 degrees, and set it down: each hand follows the box.
fn dual_carry(req: &Value) -> Res<Value> {
    let scene = scene(req)?;
    let from = both(req, "q")?;
    let [a, b] = arms();
    // the box: 44 x 5 x 6 cm, along x (from hand to hand)
    let size = [0.44, 0.05, 0.06];
    let c0 = DVec3::new(0.56, -0.22, size[2] / 2.0);
    let ends = [
        DVec3::new(-0.16, 0.0, size[2] / 2.0 - 0.015),
        DVec3::new(0.16, 0.0, size[2] / 2.0 - 0.015),
    ];
    let up = DVec3::new(0.0, 0.0, ABOVE_M);
    let mut t = Task {
        scene: scene.clone(),
        at: from.clone(),
        legs: vec![],
        seed: 70,
        plans: vec![],
    };
    // grasps: hands down at the box ends, closing across the box (along y)
    let box0 = DAffine3::from_translation(c0);
    let grasp_world = |bx: DAffine3, i: usize| bx.transform_point3(ends[i]);
    let yaw = std::f64::consts::FRAC_PI_2;
    let q_above = [
        down_ik(&a, grasp_world(box0, 0) + up, yaw, &from[0])?,
        down_ik(&b, grasp_world(box0, 1) + up, yaw, &from[1])?,
    ];
    t.plan(q_above, "both over the box", [OPEN_M, OPEN_M], None)?;
    let tools = [a.end_effector(&t.at[0]), b.end_effector(&t.at[1])];
    t.push(lines(
        &t.at,
        [
            Some(DAffine3 {
                translation: grasp_world(box0, 0),
                ..tools[0]
            }),
            Some(DAffine3 {
                translation: grasp_world(box0, 1),
                ..tools[1]
            }),
        ],
        "both down to it",
        [OPEN_M, OPEN_M],
    )?);
    let grips = [
        a.end_effector(&t.at[0]).inverse() * box0,
        b.end_effector(&t.at[1]).inverse() * box0,
    ];
    t.push(DualSeg::grip(
        "both grasp",
        &t.at.clone(),
        [[OPEN_M, size[1]], [OPEN_M, size[1]]],
        Some(pose7(box0)),
    ));
    // the box's path: up, across while turning, down
    let lift_h = 0.22;
    let turn = 40f64.to_radians();
    let c1 = DVec3::new(0.56, 0.24, size[2] / 2.0);
    let n = 90;
    let box_at = |s: f64| -> DAffine3 {
        // s in [0, 3]: up, across, down
        let (p, r) = if s <= 1.0 {
            (c0 + DVec3::Z * lift_h * ease(s), 0.0)
        } else if s <= 2.0 {
            let u = ease(s - 1.0);
            (c0.lerp(c1, u) + DVec3::Z * lift_h, turn * u)
        } else {
            (c1 + DVec3::Z * lift_h * (1.0 - ease(s - 2.0)), turn)
        };
        DAffine3::from_translation(p) * DAffine3::from_rotation_z(r)
    };
    let mut q = [Vec::new(), Vec::new()];
    let mut obj = Vec::new();
    let mut seed = t.at.clone();
    for k in 1..=3 * n {
        let bxp = box_at(k as f64 / n as f64);
        for i in 0..2 {
            let arm = &arms()[i];
            let target = bxp * grips[i].inverse();
            let r = arm
                .solve_pose_ik(target, &seed[i], 100)
                .map_err(|e| e.to_string())?;
            if r.position_error_m > 2e-3 || r.orientation_error_rad > 1e-2 {
                return Err(format!(
                    "arm {} cannot follow the box ({:.0} mm off)",
                    i + 1,
                    1e3 * r.position_error_m
                ));
            }
            seed[i] = r.q;
            q[i].push(seed[i].clone());
        }
        obj.push(pose7(bxp));
    }
    t.push(DualSeg {
        label: "carry it together".into(),
        q,
        opening: [[size[1]; 2]; 2],
        object: Some(obj),
    });
    let end = pose7(box_at(3.0));
    t.push(DualSeg::grip(
        "both let go",
        &t.at.clone(),
        [[size[1], OPEN_M], [size[1], OPEN_M]],
        Some(end),
    ));
    let tools = [a.end_effector(&t.at[0]), b.end_effector(&t.at[1])];
    t.push(lines(
        &t.at,
        [
            Some(DAffine3 {
                translation: tools[0].translation + up,
                ..tools[0]
            }),
            Some(DAffine3 {
                translation: tools[1].translation + up,
                ..tools[1]
            }),
        ],
        "both up",
        [OPEN_M, OPEN_M],
    )?);
    t.plan(
        [HOME.to_vec(), HOME.to_vec()],
        "both home",
        [OPEN_M, OPEN_M],
        None,
    )?;
    Ok(t.reply(json!({ "size": size, "start": pose7(box0) })))
}

fn ease(s: f64) -> f64 {
    0.5 - 0.5 * (std::f64::consts::PI * s.clamp(0.0, 1.0)).cos()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn home2() -> Value {
        json!([HOME, HOME])
    }

    #[test]
    fn random_goals_are_clear_and_planned_apart() {
        for seed in 1..6 {
            let g = dual_random(&json!({ "q": home2(), "seed": seed })).unwrap();
            let r = dual_plan(&json!({ "q": home2(), "goal": g["goal"], "seed": seed })).unwrap();
            assert!(r["info"]["clear"].as_bool().unwrap(), "{}", r["info"]);
            assert!(
                r["info"]["min_gap_m"].as_f64().unwrap() > ARM_MARGIN_M * 0.9,
                "{}",
                r["info"]
            );
        }
    }

    #[test]
    fn hands_a_bar_over_without_the_arms_touching() {
        let r = dual_handover(&json!({ "q": home2() })).unwrap();
        let info = &r["info"];
        assert!(info["clear"].as_bool().unwrap(), "{info}");
        assert!(info["min_gap_m"].as_f64().unwrap() > 0.0, "{info}");
        // ends where the bar was set down, both arms home
        let segs = r["segments"].as_array().unwrap();
        assert!(segs.len() > 8);
    }

    #[test]
    fn carries_a_box_together_keeping_its_length_between_the_hands() {
        let r = dual_carry(&json!({ "q": home2() })).unwrap();
        let info = &r["info"];
        assert!(info["clear"].as_bool().unwrap(), "{info}");
        let segs = r["segments"].as_array().unwrap();
        let carry = segs
            .iter()
            .find(|s| s["label"] == "carry it together")
            .unwrap();
        let (a, b) = (arm(), arm2());
        let q1 = carry["q"].as_array().unwrap();
        let q2 = carry["q2"].as_array().unwrap();
        let tip = |arm: &SerialChain, q: &Value| arm.end_effector(&floats(q).unwrap()).translation;
        let d0 = tip(&a, &q1[0]).distance(tip(&b, &q2[0]));
        for (x, y) in q1.iter().zip(q2) {
            let d = tip(&a, x).distance(tip(&b, y));
            assert!(
                (d - d0).abs() < 4e-3,
                "hands {d:.4} m apart, {d0:.4} at the grasp"
            );
        }
    }
}

#[cfg(test)]
mod probe {
    use super::*;

    #[test]
    #[ignore = "prints timings"]
    fn timings() {
        let home = json!([HOME, HOME]);
        let mut ms = vec![];
        let mut kinds = std::collections::BTreeMap::<String, usize>::new();
        let mut touches = 0;
        for seed in 1..41 {
            let g = dual_random(&json!({ "q": home, "seed": seed })).unwrap();
            let t = std::time::Instant::now();
            let r = dual_plan(&json!({ "q": home, "goal": g["goal"], "seed": seed })).unwrap();
            ms.push(t.elapsed().as_secs_f64() * 1e3);
            *kinds
                .entry(r["info"]["proposer"].as_str().unwrap().into())
                .or_default() += 1;
            touches += usize::from(r["info"]["straight_touches"].as_bool().unwrap());
        }
        ms.sort_by(f64::total_cmp);
        println!(
            "plan: median {:.1} ms, max {:.1}; {kinds:?}; straight touches {touches}/40",
            ms[20], ms[39]
        );
        for (name, f) in [
            ("handover", dual_handover as fn(&Value) -> Res<Value>),
            ("carry", dual_carry),
        ] {
            let t = std::time::Instant::now();
            let r = f(&json!({ "q": home })).unwrap();
            println!(
                "{name}: {:.1} ms, {}",
                t.elapsed().as_secs_f64() * 1e3,
                r["info"]
            );
        }
    }
}
