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
  chain along the links), optional exact convex hulls that decide near
  contact (`SerialChain::from_urdf_with_hulls`; GJK lower bounds against
  the arm itself and the scene), self-collision checking (pairs from an
  SRDF, as MoveIt does, or sampled) and damped-least-squares position and
  full-pose IK. `assets/panda_arm.urdf` is a Franka Panda whose capsules
  contain MoveIt's collision meshes, and `assets/panda_hulls.txt` those
  meshes themselves (they are convex); `tests/urdf.rs` checks its
  kinematics against Franka's published DH parameters (to 1e-12) and plans
  around a self-collision.
- `MotionProblem`: a static `ManipScene` plus a `robot_foresight::ForecastSet`
  of predicted agents (hands, people, other arms). `segment_is_clear` checks
  a straight joint motion against the scene and the arm itself along its
  whole length, not at samples (conservative advancement with per-link
  motion bounds); planner edges and retimed paths go through it.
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
- `tuning` and the `robot-manipulation-mcp` server (feature `mcp`): tunable
  parameters and deterministic train/test benchmark suites, for an AI agent
  to tune (see [Tuning with an agent](#tuning-with-an-agent)).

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
motion pipeline takes about 2.5 ms and 0.3 ms respectively; the grasp
pipeline, which solves full-pose IK for each candidate, about 0.8 ms.

Dependencies: `robot_foresight`, `glam`, `serde`, `roxmltree`.

## Against MoveIt 2

`bench/moveit` plans the same Franka Panda queries with this crate and with
MoveIt 2 (ROS 2 Jazzy, OMPL RRTConnect, `moveit_resources_panda`), in three
scenes (no obstacles, a table with a post, a bookcase), and checks every
returned path with MoveIt's own collision checker on the Panda's meshes
(waypoints interpolated at 0.01 rad). One machine, single-threaded, one run.

The collision models agree: on 3000 random configurations (1000 per scene)
this crate and MoveIt give the same verdict on every one. Capsules are the
quick first test and the Panda's convex collision meshes decide near
contact, so nothing MoveIt calls colliding is free here and nothing it
calls free is lost.

Queries sampled free in MoveIt's model (300):

| | solved | median | p95 | collision-free paths |
|---|---|---|---|---|
| robot_manipulation | 300/300 | 2.3 ms | 16 ms | 300/300 |
| MoveIt 2 | 286/300 | 14.5 ms (own `planning_time` 11.7 ms) | 24 ms | 277/286 |

Queries sampled free in an earlier, capsule-only version of this crate's
model (300, all free for MoveIt):

| | solved | median | p95 | collision-free paths |
|---|---|---|---|---|
| robot_manipulation | 300/300 | 2.2 ms | 14 ms | 300/300 |
| MoveIt 2 | 292/300 | 11.3 ms (own `planning_time` 6.9 ms) | 23 ms | 286/292 |
| ... of them, the 55 the straight joint path cannot solve: robot_manipulation | 55/55 | 10.3 ms | 34 ms | 55/55 |
| ... MoveIt 2 | 47/55 | 18.7 ms | 30 ms | 41/47 |

MoveIt's failures are trajectories its own `ValidateSolution` rejected, and
its colliding paths are ones that check passed: both come from collisions
between the discretely checked states of OMPL and the time-parameterized
trajectory. Every path this crate returned was free in MoveIt's own check,
because edges and retimed paths are checked continuously, not at samples.

Where it is behind: on queries the straight path cannot solve, its p95 is
about MoveIt's (34 against 30 ms) and its paths are 9 % longer (7.1 rad
median against 6.5 rad); RRT-Connect's step (1.5 rad by default) is the
one the tuning session below chose. Durations are not compared (velocity
limits only here, velocity and acceleration in MoveIt). Setup and caveats:
`bench/moveit/README.md`.

## Tuning with an agent

`robot-manipulation-mcp` is a [Model Context Protocol](https://modelcontextprotocol.io)
server over stdio. An agent such as Claude Code reads the parameters, sets
them, scores them on a benchmark suite and keeps the history:

```bash
cargo build --release --features mcp
claude mcp add robot-manipulation -- target/release/robot-manipulation-mcp --log tuning.jsonl
```

| tool | does |
|---|---|
| `list_suites` | the suites and what their metrics mean |
| `get_parameters` | name, description, bounds, default and current value of each |
| `set_parameters` / `reset_parameters` | change them (bounds enforced, integers rounded) |
| `evaluate` | score the current values on the `train` or `test` split |
| `get_history` | every evaluation with its parameters and metrics |

Two suites, deterministic except for timings:

- `panda_planning`: the Panda in the three scenes above, random collision-free
  queries; planner, retiming and certifier parameters. Metrics: solved rate,
  median and p95 planning time, path length, duration, and paths that
  collide when re-checked every 0.005 rad and 2 ms (must stay 0).
- `conveyor`: the conveyor pick of the showcase with a wobbling belt; filter,
  MPC, servo and grasp parameters. Metrics: success rate, time to grasp,
  failed grasps, and RMS and peak joint acceleration (so a faster setting
  cannot hide that it drives the arm harder).

The agent tunes on `train` and confirms on `test`. One session (Claude Code
as the agent, 150 queries per scene, 200 episodes; the planning rows predate
the convex hulls):

| suite | setting | split | result |
|---|---|---|---|
| `panda_planning` | defaults | test | solved 99.6 %, median 1.5 ms, p95 23.5 ms, 0 colliding |
| | `rrt.step_rad` 0.3 → 1.5 | test | solved 99.8 %, median 1.5 ms, p95 8.7 ms, 0 colliding, path +2.4 %, duration 1.5 → 1.6 s |
| `conveyor` | defaults | test | 200/200, grasp 1.69 s, joint accel RMS 8.7 / peak 18.4 rad/s² |
| | `mpc.effort_weight` 1e-4 → 0, `servo.control_hz` 500 → 1000 | test | 200/200, grasp 1.45 s, RMS 5.1 / peak 15.2 rad/s² |

Settings that only helped on `train` (a 0.05 s retiming step, more shortcut
attempts) were dropped. Dropping the MPC effort weight alone is 10 % faster
but drives the arm harder (peak 24 rad/s²); with the faster servo it is both
faster and gentler. 750 Hz scores the same as 1000 Hz because the servo runs
on the simulation's 1 ms tick.

The held-out split also found a bug, not just a setting: with the defaults,
2 of 450 test paths collided when re-checked densely. Planner edges had been
checked at samples 0.05 rad apart, and the retimed path only at its samples.
Both now use `MotionProblem::segment_is_clear`, which bounds how fast each
link (and, for a self-collision pair, each link relative to the other) can
move and certifies the whole motion; the first version cost over 10x in planning
time, the per-link bounds brought it back to about where it was.

## Limits

- IK is local (damped least squares from a seed, with seeded restarts in
  `ReachabilityCertifier`).
- Collision geometry is capsules (or a sphere chain along the links) and
  convex hulls; URDF `<collision>` meshes are not read: capsules are fitted
  around them and hulls taken of them offline (`bench/moveit/fit_capsules.py`,
  `fit_hulls.py`). Non-convex meshes would need a convex decomposition.
  Agents (forecast hands and people) are checked against the capsules only.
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
