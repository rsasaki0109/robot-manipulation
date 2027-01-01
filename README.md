# robot-manipulation

**A motion planner for robot arms that never steps through what it should
avoid, plans around where people will be, and tells you why it failed.
In Rust; runs as a MoveIt 2 plugin, as a crate, or in your browser.**

<p align="center">
  <a href="docs/reel.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/reel.png">
    <img src="docs/reel.gif" alt="Same query, side by side: MoveIt 2's own trajectory takes the Panda's hand through a 6 mm panel (COLLISION) while this planner's goes over it (NO COLLISION); the same for the SO-101 and a shelf board. Then fast cuts: the Panda reaches cubby to cubby in a 3 x 3 cabinet, goes around where a hand will be, says why a plan failed, plans the SO-101 and a Unitree G1 arm from their URDFs, feels a bar before grasping it, picks and places a cube, lays a towel flat with a second arm, hands a bar from one Panda to another and carries a box with both; four of these at once; closing card: median 1.1–1.5 ms inside MoveIt 2, 0 colliding paths, a drop-in MoveIt 2 plugin" width="800">
  </picture></a>
  <br><sub>Every clip is planned live in the browser demo. The MoveIt 2 clips replay MoveIt's own trajectories, checked frame by frame (<a href="docs/reel.mp4">MP4</a>, <a href="tools/reel">how</a>).</sub>
</p>

<p align="center">
  <b><a href="https://rsasaki0109.github.io/robot-manipulation/">▶ Try it in your browser</a></b>
  &nbsp;·&nbsp; <a href="https://rsasaki0109.github.io/robot-manipulation/urdf.html">Drop in your own robot</a>
  &nbsp;·&nbsp; <a href="#use-it-from-moveit-2">Use it from MoveIt 2</a>
  &nbsp;·&nbsp; <a href="docs/MOVEIT.md">Benchmarks</a>
</p>

## Why

If you plan with MoveIt 2, you may have met these:

- **The arm cuts through a thin panel or shelf.** OMPL checks each motion
  at samples, so a link can step over anything thinner than the gap. The
  fix, a finer check, makes every plan slower and still misses some.
- **`PLANNING_FAILED`, and nothing else.** You are left to guess which
  link hit what.
- **A person walks in, and the plan is already stale.** The scene is a
  snapshot, so the arm can only stop or replan from scratch.
- **Before the first plan**, a ROS 2 workspace and a Setup Assistant
  package (41 files for the Panda).

`robot_manipulation` was built against each of these. It checks every
motion continuously, so nothing is stepped over. It names what blocks a
plan. It plans against a forecast of where people and objects will be.
It reads an arm from its URDF alone. And where you already use MoveIt, it
drops in as a planner plugin, so your code stays the same.

## Against MoveIt 2, measured

<p align="center">
  <img src="docs/planner_comparison.svg" alt="Median planning time against the share of queries answered with a collision-free path, for robot_manipulation, MoveIt 2 and plainmp, on the Panda's query sets" width="720">
</p>

The same queries for both planners, on the Franka Panda, the SO-101 and
AgiBot's X2. MoveIt 2 runs on ROS 2 Jazzy with OMPL RRT-Connect and its
default settings. **Every returned path was checked by MoveIt's own
collision checker on the meshes**, and the two checkers agreed on all
3000 random Panda configurations tried.

| | MoveIt 2 (OMPL) | robot_manipulation |
|---|---|---|
| Paths that collide | 2–5% on the Panda; 15–19% on the SO-101's shelves; 8–13% with two arms | **none**, on any query |
| To stop that | a finer check: 15–250× slower, still ~1 in 100 | nothing to tune |
| Median planning time | 7–37 ms | **0.8–4.3 ms** |
| Panda queries solved | 94–98% | **100%** |
| When a plan fails | `PLANNING_FAILED` | which link hits what, how deep, where |
| Setup | ROS 2 + a configuration package | a URDF |

**Inside MoveIt itself**, as a planner plugin in place of OMPL, on the
Panda: every query was solved, and none of the paths collided. The median
was **1.1–1.5 ms against OMPL's 8.6–11.9 ms**, and 1.3–1.7 ms against
23–25 ms for pose goals. That includes MoveIt's own request adapters and
its validation of the result.

**Two arms**, two Pandas over one table planned as 14 joints, on 100
queries where the arms would meet moving straight: 8–13% of MoveIt 2's
trajectories put one arm through the other, in MoveIt's own model, and
5× its edge-check resolution still leaves 1–3%. Here none do. It also
plans 2–3× quicker by the median (10.2–10.4 ms against 24–31 ms), and
its paths are shorter (7.7–8.0 rad against 8.3–8.4) and run about 15%
quicker (2.7 s against 3.2 s, both timed by MoveIt's TOTG)
([details](docs/MOVEIT.md#two-arms-where-the-arms-meet)).

Where it loses: [plainmp](docs/MOVEIT.md#against-plainmp) plans 6–14×
quicker by the median. Its sphere model disagrees with MoveIt's on 13% of
states, and 14–17% of its paths collide. Every table, the method and the
scripts to rerun them are in [docs/MOVEIT.md](docs/MOVEIT.md).

## See it

<table>
<tr>
<td width="50%"><a href="docs/moveit.mp4"><img src="docs/moveit.gif" alt="MoveIt 2's own path for a thin-panel query cuts the 6 mm panel; this crate's path goes over it" width="100%"></a><br><b>Thin obstacles.</b> MoveIt 2's own trajectory cuts a 6 mm panel by 0.9 cm. This one goes over it.</td>
<td width="50%"><a href="docs/shelves.mp4"><img src="docs/shelves.gif" alt="MoveIt 2 takes the SO-101's gripper up through a shelf board; this crate's path comes out from under it" width="100%"></a><br><b>Shelves, on a URDF arm.</b> The SO-101 goes through a board under MoveIt 2, and comes out from under it here.</td>
</tr>
<tr>
<td><a href="docs/hand.mp4"><img src="docs/hand.gif" alt="Planned blind to a hand, the arm hits it; told it, but kept straight, the arm waits; with the forecast, it goes around where the hand will be and arrives first" width="100%"></a><br><b>A hand in the way.</b> Blind to it, the arm hits it. Kept to a straight path, it waits. Told where the hand will be, it goes around and arrives 1.8 s sooner.</td>
<td><a href="docs/urdf.mp4"><img src="docs/urdf.gif" alt="The SO-101 and the Unitree G1's arm, loaded from their URDF folders in the browser and planned around a post" width="100%"></a><br><b>Any arm, from its URDF.</b> Drop the folder on the page: the arm, its meshes and its self-collision pairs are read from it. No SRDF, no config package.</td>
</tr>
<tr>
<td><img src="docs/probe.gif" alt="Reactive grasping fails twice on a bar with a heavy end; active grasping touches, hefts, then grasps over the centre of mass" width="100%"><br><b>Active manipulation.</b> It touches and hefts an uncertain bar before grasping it, choosing the probe that helps most.</td>
<td><a href="docs/features.mp4"><img src="docs/features.gif" alt="The browser demo: planning around a post, pick and place, active grasping, and two arms laying a towel flat" width="100%"></a><br><b>Pick and place, cloth, two arms.</b> All of it in the browser demo, at a real cell's pace.</td>
</tr>
</table>

## Use it from MoveIt 2

`ros/robot_manipulation_moveit` is a MoveIt 2 planner plugin. It takes
OMPL's place in the planning pipeline, so your MoveIt configuration and
code stay as they are. MoveIt's request adapters still run before it, and
its `ValidateSolution` still checks the result.

```sh
cd ~/ws/src && ln -s /path/to/robot-manipulation/ros/robot_manipulation_moveit
cd ~/ws && colcon build --packages-select robot_manipulation_moveit
```

Add its pipeline, `config/robot_manipulation_planning.yaml`, to your
MoveIt configuration, then ask for it:

```python
params = PlanRequestParameters(moveit, "")
params.planning_pipeline = "robot_manipulation"   # instead of "ompl"
```

It takes joint goals and hand poses (`setPoseTarget`), and the planning
scene's boxes. The trajectory is timed on the path that was checked.
Details: [ros/robot_manipulation_moveit](ros/robot_manipulation_moveit/README.md).

## Use it from Rust

```toml
[dependencies]
robot_manipulation = { git = "https://github.com/rsasaki0109/robot-manipulation" }
glam = "0.29"
```

```rust
use std::sync::Arc;
use glam::DVec3;
use robot_manipulation::tuning::static_problem;
use robot_manipulation::{default_motion_pipeline, Aabb, SerialChain};

// any arm, from its URDF: base and tip found, collision meshes read
let arm = SerialChain::from_urdf_file("assets/panda_arm.urdf".as_ref(), None)?
    .with_self_collision(1000, 1);
let post = Aabb { min_m: DVec3::new(0.45, -0.05, 0.0), max_m: DVec3::new(0.55, 0.05, 0.8) };
let start = vec![-0.8, 0.3, 0.0, -2.0, 0.0, 2.3, 0.8];
let goal = vec![0.8, 0.3, 0.0, -2.0, 0.0, 2.3, 0.8];

let problem = static_problem(&Arc::new(arm), &[post], start, goal);
match default_motion_pipeline(0).decide(&problem).selected() {
    Some(plan) => println!("{:.2} s", plan.candidate.solution.duration_s()), // 1.60 s, around the post
    None => println!("{}", problem.diagnose().summary()), // why, by name
}
```

Or run the examples:

```sh
cargo run --release --example plan_urdf -- robot.urdf   # 20 random queries for any arm
cargo run --example arm_shared_workspace                # around a forecast hand
```

## Use it in the browser

[The demo](https://rsasaki0109.github.io/robot-manipulation/) is this
crate compiled to WebAssembly, with no server behind it. It has tabs for
planning (with a hard scene: cubby to cubby in a 3 x 3 cabinet, the hand
level), pick and place, active grasping, cloth with two arms, and two arms
planned together (hand a bar over, carry a box between them).
[Your own robot](https://rsasaki0109.github.io/robot-manipulation/urdf.html):
drop its folder (the URDF and its STL or OBJ meshes) on the page. Nothing
is uploaded. [Tab by tab](docs/BROWSER.md).

## How it works

- **Continuous collision checking.** A motion is accepted only where the
  clearance left covers how far any link can sweep along it. So there is
  no resolution to tune, and nothing thin slips between two samples.
- **Exact geometry where it matters.** Capsules give the quick first test.
  Near contact, the convex pieces of the collision meshes decide (GJK),
  then the mesh triangles below a millimetre.
- **Two arms in one plan.** `DualArmPlanner` plans both arms at once (14
  joints for two Pandas), every motion checked continuously against the
  scene, each arm itself and the other arm.
- **Forecast-aware timing.** Any path is retimed against predicted hands,
  people or arms, so the robot slows, waits or goes around them.
- **Proposers and certifiers.** Straight lines, RRT-Connect and learned
  proposers all go through the same certifier, so a learned stage cannot
  return an unchecked motion.

More, from grasping to perception in the loop and tuning with an AI agent
over MCP: [docs/LIBRARY.md](docs/LIBRARY.md).

## Limits

- IK is local: damped least squares, with random restarts.
- Obstacles are boxes and spheres. Forecast agents are checked against
  capsules only.
- URDF: one serial chain; mimic, floating and planar joints are not
  supported. COLLADA meshes are not read.
- The MoveIt plugin takes joint and pose goals only, with no path
  constraints.

The full list: [docs/LIBRARY.md](docs/LIBRARY.md#limits).

## History

Split out of [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine)
(`modules/robot-manipulation`, ADR 037) with its history.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
