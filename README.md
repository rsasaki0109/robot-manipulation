# robot-manipulation

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/hero.png">
    <img src="docs/hero.gif" alt="Two 6-DOF arms share a workspace with a resting hand that is forecast to withdraw at t = 2 s. The classical direct sweep stops in front of the hand, waits 1.8 s and arrives at 3.00 s; the learned via-point route swings under the hand's forecast, certifies, and arrives at 1.40 s" width="900">
  </picture>
  <br><sub>Rendered with the <a href="https://github.com/rsasaki0109/RobotNativeEngine">Robot Native Engine</a> wgpu renderer from the planned trajectories of <code>examples/arm_shared_workspace.rs</code>. The arm is drawn as its collision model; the learned route keeps at least 0.21 m from the hand.</sub>
</p>

Arm motion and grasp planning around a world that keeps moving, with learned
and classical stages behind the same certifiers. Built on
[robot-foresight](https://github.com/rsasaki0109/robot-foresight).

A motion planner that treats the workspace as static has two options when a
person reaches into it: stop, or replan from scratch. `robot_manipulation`
plans against the person's forecast instead:

- `SerialChain`: a serial arm of revolute and prismatic joints, from DH
  parameters or URDF (`SerialChain::from_urdf`), with forward kinematics,
  capsule collision geometry (from URDF collision primitives, or a sphere
  chain along the links), self-collision checking (pairs from an SRDF, as
  MoveIt does, or sampled) and damped-least-squares position and full-pose
  IK. `assets/panda_arm.urdf` is a Franka Panda whose capsules contain
  MoveIt's collision meshes; `tests/urdf.rs` checks its kinematics against
  Franka's published DH parameters (to 1e-12) and plans around a
  self-collision.
- `MotionProblem`: a static `ManipScene` plus a `robot_foresight::ForecastSet`
  of predicted agents (hands, people, other arms).
- `time_scale_path`: path-velocity decomposition. Any geometric joint path is
  retimed by a search over (path position, time), so the arm slows, waits and
  resumes around the predicted motion. Every motion proposer reuses it.
- Motion proposers `DirectJointProposer`, `RrtConnectProposer` and
  `LearnedViaPointProposer`, gated by `MotionCertifier`.
- Grasps: `AntipodalGraspSampler`, `AntipodalQualityCritic`,
  `LearnedGraspScorer` and `ReachabilityCertifier`, which certifies the
  pre-grasp and grasp tool poses (approach and jaw direction, not only
  position) by IK and returns the joint configurations.
- Active grasping: `ObjectBelief` is a particle belief over a bar's planar
  pose and centre of mass. `best_grasp` picks the top-down grasp most likely
  to lift it; `grasp_outcome` is the quasi-static contact model (a finger
  lands on the top face, the jaws close on air, the bar slips or holds), and
  each outcome is an observation (`observe_over`, `observe_clear`,
  `observe_jaws_aligned`, `observe_wrist_torque`).
- Moving while perceiving: `run_episode` picks a box off a conveyor with a
  wrist camera (`WristCamera`: rate, latency, range-dependent noise), a
  Kalman filter that fuses delayed frames at their capture time and predicts
  forward (`MotionFilter`), a task-space MPC (`TaskSpaceMpc`) and a joint
  servo, all on one simulated clock at their own rates. `Architecture`
  chooses between re-planning continuously (`Streaming`) and stopping to
  look, then running one open-loop plan (`StopAndGo`).
- `default_motion_pipeline` and `default_grasp_pipeline` assemble the
  classical stages of a `robot_foresight::HybridPipeline`.

## Showcase

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/montage.png">
    <img src="docs/montage.gif" alt="Four planned scenes: a hand reaches into the arm's sweep and out again, and the retimed sweep waits 1.2 s and arrives at 2.40 s; the classical sweep and the learned via-point route around a resting hand; RRT-Connect goes over a post that blocks the direct sweep and arrives at 1.10 s; antipodal grasp candidates on a box, the selected one certified by IK and reached around the table and the object" width="900">
  </picture>
  <br><sub>Every pose is planner output, rendered with the Robot Native Engine. Scenes 1, 3 and 4 plan against the floor, the mount and the table drawn with them. In scene 4 only the final approach, where the gripper meets the object, ignores the object.</sub>
</p>

### Active grasping

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/active.png">
    <img src="docs/active.gif" alt="The camera's estimate of a bar is about 3 cm off and its steel-headed end is heavy. Attempt 1 (P 18%) lands a finger on the top face; the touch narrows the belief across the bar from 2.2 to 1.0 cm. Attempt 2 (P 30%) closes on the bar, which squares it up, but the bar turns in the grip when lifted; the wrist torque puts the centre of mass 7.8 cm from the grip. Attempt 3 grasps over it and lifts the bar" width="900">
  </picture>
  <br><sub>The camera's estimate is off and the weight is hidden. Each grasp is the belief's most likely to succeed; what it does comes from the contact model applied to the hidden true state, and the belief learns only what the gripper would feel. Blue dots: possible bar centres; orange: possible centres of mass.</sub>
</p>

The world here is the same simplified model the planner scores with, not
a physics engine: the video shows the belief loop, not sim-to-real
robustness.

### Moving while perceiving

<p align="center">
  <picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/conveyor.png">
    <img src="docs/conveyor.gif" alt="Split view of a box on a conveyor whose speed wobbles by 15 %. Left, stop-look-plan-move: the arm stops, looks for 0.5 s, runs its intercept plan blind, misses, lifts, looks again and grasps at 3.93 s. Right, perception, MPC and servo running at once: the arm tracks the box, descends once the estimate is sharp and grasps at 1.57 s. A closing card gives the 50-seed statistics" width="900">
  </picture>
  <br><sub>Both panels run <code>run_episode</code> on the same scene, seed and camera noise; only the architecture differs. Blue dots: camera frames as they reach the estimator (grey: frames the stop-and-go arm ignores while moving). Ring: the estimate the planner acts on. Coloured dots: the tool path it intends.</sub>
</p>

`cargo run --release --example conveyor_pick` over 50 seeds (camera 30 Hz
with 60 ms latency, MPC 50 Hz, servo 500 Hz, tool limits 0.6 m/s and
3 m/s², both filters told that the belt runs along y):

| belt | architecture | grasped | median | p90 |
|---|---|---|---|---|
| steady 15 cm/s | stop-and-go, look 0.5 s | 50/50 | 1.93 s | 4.23 s |
| steady 15 cm/s | stop-and-go, look 1.0 s | 49/50 | 2.30 s | 2.30 s |
| steady 15 cm/s | streaming | 50/50 | 1.69 s | 1.77 s |
| ±15 % wobble | stop-and-go, look 0.5 s | 37/50 | 1.95 s | 4.35 s |
| ±15 % wobble | stop-and-go, look 1.0 s | 26/50 | 2.28 s | 2.33 s |
| ±15 % wobble | streaming | 50/50 | 1.71 s | 2.15 s |

On a steady belt a careful stop-and-go arm gets there, about 0.6 s later.
When the belt's speed wanders, a plan extrapolated from one look goes stale
before it lands, and retrying costs a full stop-look-plan cycle each time;
the streaming arm keeps correcting and does not notice. It is not faster on
every seed (stop-and-go wins seeds 1 and 9 with the 0.5 s look), and the
video's seed 5 is one where stop-and-go misses once. The world is a
kinematic simulation with the same contact model the planners use, not a
physics engine; planning compute time is charged to neither architecture.

## Example

```bash
cargo run --example arm_shared_workspace
```

An antipodal grasp is chosen by friction and a learned scorer and certified by
IK. The swing across the table must pass where a hand rests until t = 2 s: the
classical direct sweep waits 1.8 s and arrives at 3.00 s, while a learned
via-point route swings the arm under the hand, certifies, and arrives at
1.40 s. The models are labelled stand-ins with the shapes a trained network
would have.

The GIF above is rendered from this example's planned trajectories by
[`tools/hero`](tools/hero), a separate Rust crate (it pulls in wgpu) that
draws the 3D frames with RNE's renderer, adds the labels and timeline from the
same trace, and encodes the GIF and a still poster:

```bash
cargo run --example arm_shared_workspace -- --trace > target/hero-trace.jsonl
cargo run --release --manifest-path tools/hero/Cargo.toml -- target/hero-trace.jsonl docs/hero.gif
cargo run --release --manifest-path tools/hero/Cargo.toml -- montage docs/montage.gif
cargo run --release --manifest-path tools/hero/Cargo.toml -- active docs/active.gif
cargo run --release --manifest-path tools/hero/Cargo.toml -- conveyor docs/conveyor.gif
```

The montage and the active-grasping video plan and simulate their scenes in
the tool itself (`tools/hero/src/montage.rs`, `tools/hero/src/active.rs`);
the conveyor video renders two `run_episode` runs (`tools/hero/src/conveyor.rs`).

No GPU is needed: Mesa's lavapipe Vulkan driver (`mesa-vulkan-drivers`)
renders it on the CPU in about 30 s.

## Use

```toml
[dependencies]
robot_manipulation = { git = "https://github.com/rsasaki0109/robot-manipulation" }
```

```bash
cargo test
cargo bench --bench planning
```

`benches/planning.rs` times the example's swing past a resting hand
(`shared_workspace`, where retiming around the forecast dominates) and a post
that forces RRT-Connect to search (`post`). On one cloud CPU core the full
motion pipeline takes about 2.5 ms and 0.56 ms respectively; the grasp
pipeline, which solves full-pose IK for each candidate, about 0.8 ms.

Dependencies: `robot_foresight`, `glam`, `serde`, `roxmltree`.

## Against MoveIt 2

`bench/moveit` plans the same Franka Panda queries with this crate and with
MoveIt 2 (ROS 2 Jazzy, OMPL RRTConnect, `moveit_resources_panda`), in three
scenes (no obstacles, a table with a post, a bookcase), and checks every
returned path with MoveIt's own collision checker on the Panda's meshes
(waypoints interpolated at 0.01 rad). One machine, single-threaded, one run.

Queries sampled free in this crate's model (300; all also free for MoveIt):

| | solved | median | p95 | collision-free paths |
|---|---|---|---|---|
| robot_manipulation | 300/300 | 1.2 ms | 13 ms | 300/300 |
| MoveIt 2 | 292/300 | 11.3 ms (own `planning_time` 6.9 ms) | 23 ms | 286/292 |
| ... of them, the 72 the straight joint path cannot solve: robot_manipulation | 72/72 | 6.2 ms | 25 ms | 72/72 |
| ... MoveIt 2 | 64/72 | 17.1 ms | 29 ms | 58/64 |

MoveIt's failures are trajectories its own `ValidateSolution` rejected, and
its colliding paths are ones that check passed: both come from collisions
between the discretely checked states of OMPL and the time-parameterized
trajectory.

Queries sampled free in MoveIt's model (300):

| | solved | median | collision-free paths |
|---|---|---|---|
| robot_manipulation | 137/300 | 1.3 ms | 137/137 |
| MoveIt 2 | 286/300 | 14.5 ms | 277/286 |

So it is not yet a MoveIt replacement: the capsules contain the meshes and
never call a colliding state free (0 of 3000 random states), but they give
up about a third of the free space (68 % of MoveIt-free states are free
here), mostly at the wrist, where the forearm (link 5) and link 7 capsules
meet. On the problems it accepts it is about 10x faster and every path it
returned was collision-free. Path lengths are within a few percent;
durations are not compared (velocity limits only here, velocity and
acceleration in MoveIt). Setup and caveats: `bench/moveit/README.md`.

## Limits

- IK is local (damped least squares from a seed, with seeded restarts in
  `ReachabilityCertifier`).
- Collision geometry is capsules (or a sphere chain along the links);
  URDF `<collision>` meshes are not read, and capsules fitted around them
  (`bench/moveit/fit_capsules.py`) are conservative: about a third of the
  Panda's free space is lost (see above).
- URDF: one serial base-to-tip path; mimic, floating and planar joints are
  rejected; joints off that path (such as the Panda's fingers) are fixed.
- The collision-probability model assumes isotropic Gaussian error and
  independent agents.

## History

Split out of [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine)
(`modules/robot-manipulation`, ADR 037) with its history.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
