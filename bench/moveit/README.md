# Panda benchmark against MoveIt 2

Plans the same Franka Panda queries with `robot_manipulation` and with
MoveIt 2 (ROS 2 Jazzy, OMPL RRTConnect, the `moveit_resources_panda`
configuration), then checks every returned path with MoveIt's own collision
checker on the Panda's collision meshes.

MoveIt's trajectories are checked as they are, not as straight lines
between the samples its pipeline returns. Its last step, the time
parameterization (TOTG), rounds the path's corners and samples the result
every 0.1 s, too sparsely to follow those corners. So `plan` runs the same
parameterization (MoveIt's defaults) itself after planning, timed with
it, and keeps its samples every 5 ms. The 0.1 s samples among them are
checked as MoveIt's `ValidateSolution` checks them (a collision fails
the plan), and `validate` checks the 5 ms samples. `SPARSE=1` keeps
MoveIt's own output instead.

## Two arms

Two Pandas over one table, planned as 14 joints (`examples/dual_bench.rs`,
`dual_bench.py`; results in docs/MOVEIT.md, "Two arms"):

```bash
cargo run --release --example dual_bench -- queries target/bench/dual_queries.json 100
python3.12 bench/moveit/dual_bench.py filter target/bench/dual_queries.json
cargo run --release --example dual_bench -- plan target/bench/dual_queries.json target/bench/dual_ours.json
python3.12 bench/moveit/dual_bench.py plan target/bench/dual_queries.json target/bench/dual_moveit.json
python3.12 bench/moveit/dual_bench.py validate target/bench/dual_queries.json target/bench/dual_ours.json
python3.12 bench/moveit/dual_bench.py validate target/bench/dual_queries.json target/bench/dual_moveit.json
python3 bench/moveit/dual_summary.py target/bench/dual_ours.json target/bench/dual_moveit.json
```

`BENCH_SEED=1000` before `dual_bench plan` for further runs of this crate;
`LVSF=0.001` before `dual_bench.py plan` for MoveIt's finer edge check;
`RAW=1` for OMPL's path before the time parameterization.
`dual_bench.py totg QUERIES.json RESULTS.json` times each path with MoveIt's
TOTG (`totg_duration_s`), to compare the two planners' paths by one clock.

## Setup

Ubuntu 24.04 with ROS 2 Jazzy:

```bash
sudo apt install ros-jazzy-moveit-py ros-jazzy-moveit-resources-panda-moveit-config \
  ros-jazzy-moveit-planners-ompl ros-jazzy-moveit-configs-utils
source /opt/ros/jazzy/setup.bash
```

## Run

```bash
mkdir -p target/bench
cargo run --release --example panda_bench -- queries target/bench/queries.json 100
python3.12 bench/moveit/moveit_bench.py filter target/bench/queries.json
cargo run --release --example panda_bench -- plan target/bench/queries.json target/bench/ours.json
python3.12 bench/moveit/moveit_bench.py plan target/bench/queries.json target/bench/moveit.json
python3.12 bench/moveit/moveit_bench.py validate target/bench/queries.json target/bench/ours.json
python3.12 bench/moveit/moveit_bench.py validate target/bench/queries.json target/bench/moveit.json
python3 bench/moveit/summary.py target/bench/queries.json target/bench/ours.json target/bench/moveit.json
```

Further runs of this crate with other seeds: `BENCH_SEED=1000` (added to
every query's seed) before `panda_bench plan`.

plainmp (`bench/plainmp/plainmp_bench.py`), in a virtualenv with
`pip install plainmp` (needs `libompl-dev libeigen3-dev libspatialindex-dev`)
and without ROS sourced, then validated and compared as above:

```bash
python3 bench/plainmp/plainmp_bench.py target/bench/queries.json target/bench/plainmp.json [shortcut]
python3.12 bench/moveit/moveit_bench.py validate target/bench/queries.json target/bench/plainmp.json
```

It needs the Panda URDF at `~/.skrobot/franka_description/panda.urdf`;
the comparison used MoveIt's, with the meshes beside it and `package://`
paths made absolute.

Free-space agreement of the two collision models, and a second query set
sampled free in MoveIt's model (plan, validate and summarize it as above,
with `--no-blocked` for `summary.py`):

```bash
cargo run --release --example panda_bench -- states target/bench/states.json 1000
python3.12 bench/moveit/moveit_bench.py states target/bench/states.json target/bench/queries.json
python3.12 bench/moveit/moveit_bench.py moveit-queries target/bench/states.json \
  target/bench/queries.json target/bench/mq.json
```

Refit the capsules (prints URDF `<collision>` elements; a few minutes) and
retake the hulls (needs scipy, e.g. in a virtualenv with system packages):

```bash
python3.12 bench/moveit/fit_capsules.py
cd bench/moveit && python3.12 fit_hulls.py > ../../assets/panda_hulls.txt
```

## Any URDF

The same comparison for any URDF arm (`examples/urdf_bench.rs`,
`urdf_bench.py`): free space, a post at half the arm's reach, and three
thin shelves in front of the arm. MoveIt's
configuration is built from the URDF on the fly:
- its mesh paths are made absolute;
- an SRDF whose group is the chain from base to tip, and that disables
  every link pair this crate does not check;
- the Panda configuration's OMPL settings, with RRT-Connect;
- the URDF's velocity limits (and five times them as acceleration limits,
  which MoveIt's time parameterization needs).

Links outside the chain (the rest of a humanoid) are allowed to touch
the obstacles, as this crate does not model them.

```bash
mkdir -p target/ubench
cargo run --release --example urdf_bench -- queries path/to/so101.urdf target/ubench/q.json 100
# a humanoid's arm: ... queries X2-Ultra.urdf q.json 100 --base torso_link --tip left_wrist_roll_link
python3.12 bench/moveit/urdf_bench.py filter target/ubench/q.json
cargo run --release --example urdf_bench -- plan target/ubench/q.json target/ubench/ours.json
python3.12 bench/moveit/urdf_bench.py plan target/ubench/q.json target/ubench/moveit.json
python3.12 bench/moveit/urdf_bench.py validate target/ubench/q.json target/ubench/ours.json
python3.12 bench/moveit/urdf_bench.py validate target/ubench/q.json target/ubench/moveit.json
python3 bench/moveit/summary.py target/ubench/q.json target/ubench/ours.json target/ubench/moveit.json
```

Free-space agreement, and queries sampled free in MoveIt's model instead
(plan, validate and summarize `mq.json` as above):

```bash
cargo run --release --example urdf_bench -- states target/ubench/q.json target/ubench/states.json 1000
python3.12 bench/moveit/urdf_bench.py states target/ubench/states.json
python3.12 bench/moveit/urdf_bench.py moveit-queries target/ubench/states.json target/ubench/mq.json
```

## What is compared

- Scenes (`examples/panda_bench.rs`): no obstacles; a table with a post in
  front of the arm; a three-shelf bookcase on the table.
- Queries: 100 random start/goal pairs per scene, collision-free in this
  crate's model, minus the few MoveIt reports in collision (`filter`).
- `robot_manipulation`: `default_motion_pipeline` (straight joint path and
  RRT-Connect with shortcutting, retimed at the velocity limits and checked
  by `MotionCertifier`). Collision model: the capsules in
  `assets/panda_arm.urdf`, fitted around MoveIt's collision meshes by
  `fit_capsules.py` (every mesh triangle lies inside one capsule), the
  convex hulls of those meshes in `assets/panda_hulls.txt` (`fit_hulls.py`;
  the meshes are convex, so the hulls are the meshes), which decide near
  contact, and the self-collision exceptions of MoveIt's SRDF
  (`assets/panda.srdf`).
- MoveIt 2: `MoveItPy` `plan()` with `RRTConnectkConfigDefault`, 5 s
  timeout, one attempt, the configuration's default request and response
  adapters (time-optimal parameterization, solution validation). Collision
  model: FCL on the collision meshes.
- Time: wall time of one planning call, both in the same process-local,
  single-threaded setting on one machine. MoveIt's own `planning_time` is
  reported too.
- Validity: every returned path, linearly interpolated between its
  waypoints at 0.01 rad, checked with MoveIt's `is_state_colliding`.

## Caveats

- The collision models agree on all 3000 random states of `states`
  (the hulls are MoveIt's meshes), but they are not identical: this crate
  keeps 10 µm of slack and rounds hull vertices to 1 µm, so states closer
  than that to contact can differ. The first query set is sampled free in
  this crate's model; the second (`moveit-queries`) in MoveIt's.
- The trajectories are timed differently (velocity limits only here;
  velocity and acceleration limits in MoveIt), so durations are not
  compared; path lengths are.
- Three runs of randomized planners on one machine; the times of two runs
  of the same seed differ by up to a third.
