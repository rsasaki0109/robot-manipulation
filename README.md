# robot-manipulation

<p align="center">
  <a href="docs/reel.mp4"><picture>
    <source media="(prefers-reduced-motion: reduce)" srcset="docs/reel.png">
    <img src="docs/reel.gif" alt="A montage. MoveIt 2's own trajectory steps the Panda's hand through a 6 mm panel; this planner goes over it. MoveIt 2 takes the SO-101 up through a shelf board; this planner comes out from under it first. The Panda goes around where a hand will be; a failed plan is explained by name, the links in the post lit red; the SO-101 is planned from its URDF folder in the browser; the arm probes a bar before it grasps it; two arms lay a towel flat. Closing card: median 1.2 ms, 0 collisions, a drop-in MoveIt 2 plugin" width="800">
  </picture></a>
  <br><sub>Every clip is planned live in the browser demo. The MoveIt 2 clips replay MoveIt's own trajectories, checked frame by frame (<a href="docs/reel.mp4">MP4</a>, <a href="tools/reel">how</a>).</sub>
</p>

A motion planner for robot arms, in Rust, built to remove MoveIt 2's pains.
Every motion it returns is checked continuously, so nothing thin is stepped
over. It plans around where people and objects will be, not where they
were, and it says why a plan fails. It reads any arm from its URDF.
Use it as a MoveIt 2 planner plugin, as a Rust crate, or
[in your browser](https://rsasaki0109.github.io/robot-manipulation/).

## MoveIt 2's pains, measured

Measured against MoveIt 2 (ROS 2 Jazzy, OMPL RRT-Connect, default settings)
on the same queries, on the Panda, the SO-101 and AgiBot's X2. Every path
was checked by MoveIt's own collision checker on the meshes.

| MoveIt 2 | robot_manipulation |
|---|---|
| Paths through thin obstacles: 2–5% on the Panda, 15–19% on the SO-101's shelves | None, on any query: every motion is checked continuously |
| The fix (a finer check) costs 15–250× the time and still leaves about 1 path in 100 | No knob to set |
| Median 7–37 ms per plan, and 3–5% of the Panda's queries missed | Median 0.8–4.3 ms; every Panda query solved |
| `PLANNING_FAILED`, with no reason | Which link hits what, how deep, and where |
| A ROS 2 configuration package (41 files for the Panda) | A URDF, in Rust or in the browser |

It also runs inside MoveIt itself, as a planner plugin in place of OMPL. On
the Panda it solved every query there, with no colliding path. Its median
was 1.1–1.5 ms against OMPL's 8.6–11.9 ms, and 1.3–1.7 ms against 23–25 ms
for pose goals. The two collision checkers gave the same verdict on all
3000 random Panda configurations tried.

Where it loses: [plainmp](docs/MOVEIT.md#against-plainmp) plans 6–14×
quicker by the median, with a sphere model that disagrees with MoveIt's on
13% of states. [The limits](docs/LIBRARY.md#limits) list what is not
modelled. Every table and the method:
[docs/MOVEIT.md](docs/MOVEIT.md).

## Use it

**In MoveIt 2**: build the plugin and name its pipeline. Your MoveIt code
stays as it is.

```sh
cd ~/ws/src && ln -s /path/to/robot-manipulation/ros/robot_manipulation_moveit
cd ~/ws && colcon build --packages-select robot_manipulation_moveit
```

```python
params = PlanRequestParameters(moveit, "")
params.planning_pipeline = "robot_manipulation"   # instead of "ompl"
```

Setup and what it supports: [ros/robot_manipulation_moveit](ros/robot_manipulation_moveit/README.md).

**In the browser**: [the Panda demo](https://rsasaki0109.github.io/robot-manipulation/)
(plan, pick and place, active grasping, cloth with two arms), or
[your own robot](https://rsasaki0109.github.io/robot-manipulation/urdf.html):
drop its folder (URDF and meshes) on the page. Nothing is uploaded.
[More](docs/BROWSER.md).

**In Rust**:

```toml
[dependencies]
robot_manipulation = { git = "https://github.com/rsasaki0109/robot-manipulation" }
```

```sh
cargo run --release --example plan_urdf -- robot.urdf   # any arm, from its URDF
cargo run --example arm_shared_workspace                # around a forecast hand
```

## More

- [docs/MOVEIT.md](docs/MOVEIT.md): every comparison with MoveIt 2 and
  plainmp, on the Panda, the SO-101 and the X2, and the method.
- [docs/LIBRARY.md](docs/LIBRARY.md): what the crate holds (arms from
  URDF, forecast-aware planning, grasping, active manipulation,
  perception-in-the-loop), tuning with an AI agent over MCP, and limits.
- [docs/BROWSER.md](docs/BROWSER.md): the browser demo, tab by tab.

## History

Split out of [RobotNativeEngine](https://github.com/rsasaki0109/RobotNativeEngine)
(`modules/robot-manipulation`, ADR 037) with its history.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
