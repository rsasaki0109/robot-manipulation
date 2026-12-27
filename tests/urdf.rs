//! A real arm from URDF: the Franka Emika Panda.

use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

use glam::{DAffine3, DMat3, DVec3};
use std::sync::Arc;

use robot_foresight::{ForecastSet, ProposalContext, Proposer, SplitMix64};
use robot_manipulation::{
    default_motion_pipeline, DirectJointProposer, ManipScene, MotionProblem, SerialChain,
};

const PANDA: &str = include_str!("../assets/panda_arm.urdf");

fn panda(tip: &str) -> SerialChain {
    SerialChain::from_urdf(PANDA, "panda_link0", tip).expect("panda URDF")
}

/// Franka's published modified (Craig) DH parameters, an independent
/// description of the same arm: `T = Rx(alpha) Tx(a) Rz(q) Tz(d)`.
fn craig_flange(q: &[f64]) -> DAffine3 {
    let p = [
        (0.0, 0.0, 0.333),
        (-FRAC_PI_2, 0.0, 0.0),
        (FRAC_PI_2, 0.0, 0.316),
        (FRAC_PI_2, 0.0825, 0.0),
        (-FRAC_PI_2, -0.0825, 0.384),
        (FRAC_PI_2, 0.0, 0.0),
        (FRAC_PI_2, 0.088, 0.0),
    ];
    let mut t = DAffine3::IDENTITY;
    for ((alpha, a, d), qi) in p.iter().zip(q) {
        t = t
            * DAffine3::from_mat3(DMat3::from_rotation_x(*alpha))
            * DAffine3::from_translation(DVec3::new(*a, 0.0, 0.0))
            * DAffine3::from_mat3(DMat3::from_rotation_z(*qi))
            * DAffine3::from_translation(DVec3::new(0.0, 0.0, *d));
    }
    t * DAffine3::from_translation(DVec3::new(0.0, 0.0, 0.107))
}

fn random_q(arm: &SerialChain, rng: &mut SplitMix64) -> Vec<f64> {
    arm.joints
        .iter()
        .map(|j| rng.uniform(j.lower, j.upper))
        .collect()
}

#[test]
fn urdf_kinematics_match_the_published_dh_parameters() {
    let arm = panda("panda_link8");
    assert_eq!(arm.dof(), 7);
    let mut rng = SplitMix64::new(11);
    for _ in 0..200 {
        let q = random_q(&arm, &mut rng);
        let a = arm.end_effector(&q);
        let b = craig_flange(&q);
        assert!(a.translation.distance(b.translation) < 1e-12);
        assert!(a.matrix3.abs_diff_eq(b.matrix3, 1e-12));
    }
}

#[test]
fn the_ready_pose_puts_the_hand_where_franka_says() {
    let arm = panda("panda_hand_tcp");
    let ready = [
        0.0,
        -FRAC_PI_4,
        0.0,
        -3.0 * FRAC_PI_4,
        0.0,
        FRAC_PI_2,
        FRAC_PI_4,
    ];
    let tcp = arm.end_effector(&ready);
    // flange at (0.3069, 0, 0.5903), the TCP 0.1034 below it, pointing down
    assert!(
        tcp.translation.distance(DVec3::new(0.3069, 0.0, 0.4869)) < 1e-3,
        "{}",
        tcp.translation
    );
    assert!(tcp.matrix3.z_axis.distance(DVec3::NEG_Z) < 1e-5);
}

#[test]
fn seven_dof_pose_ik_and_limits() {
    let arm = panda("panda_hand_tcp");
    let mut rng = SplitMix64::new(5);
    let mut solved = 0;
    for _ in 0..100 {
        let q = random_q(&arm, &mut rng);
        let target = arm.end_effector(&q);
        let seed: Vec<f64> = q.iter().map(|v| v + rng.uniform(-0.3, 0.3)).collect();
        let ik = arm.solve_pose_ik(target, &seed, 300).unwrap();
        assert!(arm.within_limits(&ik.q));
        if ik.position_error_m < 1e-6 && ik.orientation_error_rad < 1e-6 {
            solved += 1;
        }
    }
    assert!(solved >= 90, "solved {solved}/100");
}

const SRDF: &str = include_str!("../assets/panda.srdf");

fn panda_with_self_collision() -> SerialChain {
    panda("panda_hand_tcp")
        .with_srdf_self_collision(SRDF)
        .expect("panda SRDF")
}

/// A swing whose straight joint-space path drives the forearm into the
/// base: free at both ends, colliding on the way.
const SWING: ([f64; 7], [f64; 7]) = (
    [-1.1, 1.7, -1.4, -2.2, -2.7, 0.9, -1.9],
    [-1.5, 1.4, 2.3, -2.8, -1.6, 0.7, 1.1],
);

fn swing(arm: SerialChain) -> MotionProblem {
    MotionProblem {
        chain: Arc::new(arm),
        scene: Arc::new(ManipScene::default()),
        forecast: Arc::new(ForecastSet::empty(0.0)),
        start_q: SWING.0.to_vec(),
        goal_q: SWING.1.to_vec(),
        start_t_s: 0.0,
        risk_threshold: 0.01,
        max_duration_s: 10.0,
    }
}

#[test]
fn panda_collision_capsules_and_srdf_pairs() {
    let arm = panda_with_self_collision();
    // every link carries capsules; the hand rides on the last chain link
    for k in 0..=7 {
        assert!(arm.capsules.iter().any(|c| c.link == k), "link {k}");
    }
    let names = |&(i, j): &(usize, usize)| {
        let (a, b) = (&arm.capsules[i].link_name, &arm.capsules[j].link_name);
        (a.as_str().min(b.as_str()), a.as_str().max(b.as_str()))
    };
    let pairs: Vec<_> = arm.self_collision_pairs.iter().map(names).collect();
    // checked as in MoveIt: base against forearm and hand ...
    assert!(pairs.contains(&("panda_hand", "panda_link0")));
    assert!(pairs.contains(&("panda_link0", "panda_link5")));
    // ... but not pairs the SRDF disables, nor parts of one rigid link
    assert!(!pairs.contains(&("panda_link0", "panda_link2")));
    assert!(!pairs.contains(&("panda_hand", "panda_link6")));
    assert!(!pairs.contains(&("panda_hand", "panda_link7")));
    let ready = [
        0.0,
        -FRAC_PI_4,
        0.0,
        -3.0 * FRAC_PI_4,
        0.0,
        FRAC_PI_2,
        FRAC_PI_4,
    ];
    assert!(arm.self_clearance(&ready) > 0.0);
    // No pairs, no check.
    assert_eq!(
        panda("panda_hand_tcp").self_clearance(&ready),
        f64::INFINITY
    );
}

#[test]
fn sampled_self_collision_pairs_without_an_srdf() {
    let arm = panda("panda_hand_tcp").with_self_collision(2000, 7);
    assert!(!arm.self_collision_pairs.is_empty());
    for &(i, j) in &arm.self_collision_pairs {
        assert!(arm.capsules[i].link.abs_diff(arm.capsules[j].link) >= 2);
    }
    // the bare kinematic chain falls back to link segments
    let mut bare = panda("panda_hand_tcp");
    bare.capsules.clear();
    let bare = bare.with_self_collision(2000, 7);
    // segment 1 (between joints 2 and 3) has zero length: never paired
    assert!(!bare
        .self_collision_pairs
        .iter()
        .any(|&(i, j)| i == 1 || j == 1));
}

#[test]
fn the_planner_goes_around_a_self_collision() {
    let arm = panda_with_self_collision();
    let (a, b) = SWING;
    assert!(arm.self_clearance(&a) > 0.0 && arm.self_clearance(&b) > 0.0);
    // The straight joint-space swing passes through the base ...
    let direct = DirectJointProposer::default()
        .propose(
            &swing(panda("panda_hand_tcp")),
            &mut ProposalContext {
                rng: SplitMix64::new(0),
            },
        )
        .unwrap();
    let worst = (0..=100)
        .map(|k| {
            let q = direct[0]
                .q_at(direct[0].duration_s() * f64::from(k) / 100.0)
                .unwrap();
            arm.self_clearance(&q)
        })
        .fold(f64::INFINITY, f64::min);
    assert!(worst < 0.0, "direct swing clearance {worst}");
    // ... so with self-collision on, the pipeline picks a path around it.
    let d = default_motion_pipeline(4).decide(&swing(arm.clone()));
    let traj = &d
        .selected()
        .unwrap_or_else(|| panic!("{}", d.summary()))
        .candidate
        .solution;
    assert_eq!(d.selected().unwrap().candidate.proposer, "rrt_connect");
    let t0 = traj.start_t_s();
    for k in 0..=400 {
        let q = traj
            .q_at(t0 + traj.duration_s() * f64::from(k) / 400.0)
            .unwrap();
        assert!(arm.self_clearance(&q) > 0.0, "self-collision at sample {k}");
    }
}

#[test]
fn the_arm_is_found_without_naming_its_links() {
    assert_eq!(
        SerialChain::urdf_arm_ends(PANDA).unwrap(),
        ("panda_link0".to_string(), "panda_hand_tcp".to_string())
    );
    let arm = SerialChain::from_urdf_arm(PANDA).unwrap();
    assert_eq!(arm.dof(), 7);
    // a gripper: the path stops where the fingers branch off, and a fixed
    // joint written with a zero axis is accepted
    let xml = r#"<robot name="r">
      <link name="base"/><link name="l1"/><link name="l2"/><link name="hand"/>
      <link name="finger_a"/><link name="finger_b"/>
      <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" velocity="1"/></joint>
      <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
        <origin xyz="0 0 0.3"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" velocity="1"/></joint>
      <joint name="mount" type="fixed"><parent link="l2"/><child link="hand"/>
        <origin xyz="0 0 0.3"/><axis xyz="0 0 0"/></joint>
      <joint name="fa" type="prismatic"><parent link="hand"/><child link="finger_a"/>
        <axis xyz="0 1 0"/><limit lower="0" upper="0.04" velocity="1"/></joint>
      <joint name="fb" type="prismatic"><parent link="hand"/><child link="finger_b"/>
        <axis xyz="0 -1 0"/><limit lower="0" upper="0.04" velocity="1"/></joint>
    </robot>"#;
    assert_eq!(
        SerialChain::urdf_arm_ends(xml).unwrap(),
        ("base".to_string(), "hand".to_string())
    );
    assert_eq!(SerialChain::from_urdf_arm(xml).unwrap().dof(), 2);
}

/// A link whose collision geometry is a mesh file.
const MESH_ARM: &str = r#"<robot name="m">
  <link name="base"/>
  <link name="l1"><collision><origin xyz="0 0 0.2"/>
    <geometry><mesh filename="package://m/meshes/block.obj" scale="0.05 0.05 0.2"/></geometry>
  </collision></link>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <axis xyz="0 0 1"/><limit lower="-3" upper="3" velocity="1"/></joint>
</robot>"#;

/// A cube from -1 to 1, as OBJ, with points inside it too.
fn block_obj() -> String {
    let mut s = String::new();
    for x in [-1, 1] {
        for y in [-1, 1] {
            for z in [-1, 1] {
                s += &format!("v {x} {y} {z}\n");
            }
        }
    }
    s + "v 0 0 0\nv 0.5 -0.2 0.9\n"
}

#[test]
fn mesh_collision_geometry_becomes_a_hull_in_a_capsule() {
    let obj = block_obj();
    let load = |f: &str| (f == "package://m/meshes/block.obj").then(|| obj.clone().into_bytes());
    let arm = SerialChain::from_urdf_with_meshes(MESH_ARM, "base", "l1", &load).unwrap();
    assert_eq!(arm.hulls.len(), 1);
    assert_eq!(
        arm.hulls[0].vertices_m.len(),
        8,
        "the inside points are not on the hull"
    );
    assert_eq!(arm.hulls[0].link_name, "l1");
    // the block is 10 x 10 x 40 cm, centred 20 cm up
    let top = arm.hulls[0]
        .vertices_m
        .iter()
        .map(|v| v.z)
        .fold(f64::MIN, f64::max);
    assert!((top - 0.4).abs() < 1e-9, "{top}");
    let c = &arm.capsules[0];
    let seg = |p: DVec3| {
        let t = ((p - c.a_m).dot(c.b_m - c.a_m) / (c.b_m - c.a_m).length_squared()).clamp(0.0, 1.0);
        p.distance(c.a_m + (c.b_m - c.a_m) * t)
    };
    assert!(arm.hulls[0]
        .vertices_m
        .iter()
        .all(|v| seg(*v) <= c.radius_m + 1e-9));
    // a mesh that cannot be loaded: the sphere chain, as before
    let none = |_: &str| None;
    let arm = SerialChain::from_urdf_with_meshes(MESH_ARM, "base", "l1", &none).unwrap();
    assert!(arm.capsules.is_empty() && arm.hulls.is_empty());
    // without a loader, meshes are not read
    assert!(SerialChain::from_urdf(MESH_ARM, "base", "l1")
        .unwrap()
        .hulls
        .is_empty());
}

#[test]
fn package_paths_are_found_beside_the_urdf() {
    let dir = std::env::temp_dir().join(format!("rm_mesh_{}", std::process::id()));
    let pkg = dir.join("m");
    std::fs::create_dir_all(pkg.join("meshes")).unwrap();
    std::fs::create_dir_all(pkg.join("urdf")).unwrap();
    std::fs::write(pkg.join("meshes/block.obj"), block_obj()).unwrap();
    let urdf = pkg.join("urdf/m.urdf");
    std::fs::write(&urdf, MESH_ARM).unwrap();
    let arm = SerialChain::from_urdf_file(&urdf, None).unwrap();
    std::fs::remove_dir_all(&dir).ok();
    assert_eq!(arm.dof(), 1);
    assert_eq!(arm.hulls.len(), 1);
}

#[test]
fn a_concave_mesh_is_split_into_convex_pieces() {
    // an L of two 4 cm bars, 30 cm long, as an OBJ with faces
    let mut obj = String::new();
    let mut base = 0;
    for (lo, hi) in [
        ([0.0, 0.0, 0.0], [0.3, 0.04, 0.04]),
        ([0.0, 0.0, 0.0], [0.04, 0.04, 0.3]),
    ] {
        for i in 0..8 {
            let c = |k: usize, b: usize| if i & b == 0 { lo[k] } else { hi[k] };
            obj += &format!("v {} {} {}\n", c(0, 1), c(1, 2), c(2, 4));
        }
        for q in [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ] {
            obj += &format!(
                "f {} {} {} {}\n",
                base + q[0] + 1,
                base + q[1] + 1,
                base + q[2] + 1,
                base + q[3] + 1
            );
        }
        base += 8;
    }
    let urdf = MESH_ARM
        .replace("scale=\"0.05 0.05 0.2\"", "scale=\"1 1 1\"")
        .replace("xyz=\"0 0 0.2\"", "xyz=\"0 0 0\"");
    let load = |_: &str| Some(obj.clone().into_bytes());
    let arm = SerialChain::from_urdf_with_meshes(&urdf, "base", "l1", &load).unwrap();
    assert!(arm.hulls.len() >= 2, "{} pieces", arm.hulls.len());
    assert_eq!(arm.capsules.len(), arm.hulls.len());
    // the far corner of the L's hull is in no piece; the L's corners are
    let inside = |p: DVec3| {
        arm.hulls.iter().any(|h| {
            h.faces.iter().all(|f| {
                let v = |i: u32| h.vertices_m[i as usize];
                let n = (v(f[1]) - v(f[0])).cross(v(f[2]) - v(f[0]));
                n.length() < 1e-12 || n.dot(p - v(f[0])) <= 1e-9
            })
        })
    };
    assert!(!inside(DVec3::new(0.2, 0.02, 0.2)));
    assert!(inside(DVec3::new(0.29, 0.02, 0.02)) && inside(DVec3::new(0.02, 0.02, 0.29)));
}
