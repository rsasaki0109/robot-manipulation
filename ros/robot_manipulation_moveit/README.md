# robot_manipulation_moveit

A MoveIt 2 planner plugin, `robot_manipulation/Planner`. It puts this
crate's planner where OMPL sits in MoveIt's planning pipeline, so code that
plans through MoveIt picks it by the pipeline's name. It was tested with
`moveit_py`; `move_group` loads planners the same way. Only the pipeline is
configured. MoveIt's request adapters
run before it and its `ValidateSolution` after it.

- **Groups:** each group of the SRDF that is one chain (`<chain
  base_link tip_link>`). The arm is read from `robot_description`, with
  its collision meshes (found through `AMENT_PREFIX_PATH`). The SRDF's
  disabled collision pairs are left out, as MoveIt does.
- **Goals:** joint-space goals (the first goal constraint's joint
  constraints), or a pose: a position constraint, with or without an
  orientation constraint, on a link fixed to the chain's tip (what
  `setPoseTarget` sends). A pose goal is turned into joints by this
  crate's IK. It starts from the current joints, then from random ones,
  and keeps a solution within the tolerances that is free of collision;
  of the first four found, it takes the one nearest the start.
- **Obstacles:** the planning scene's boxes. Other shapes are checked as
  their bounding boxes, a warning says so, and turned boxes become the
  axis-aligned box around them.
- **Trajectory:** timed by the plugin on the path it checked, from rest to
  rest along each straight stretch, within the joints' velocity and
  acceleration limits (from `joint_limits.yaml`, scaled by the request).
  It is sampled every `sample_dt` (0.1 s) and at every corner, so the
  straight joint motion between two samples is the checked path. MoveIt's
  own time parameterization would round the corners off that path, so the
  pipeline does not add it (`config/robot_manipulation_planning.yaml`).
- **Not supported:** path constraints, goal regions other than a sphere or
  a box, `terminate`, and attached objects.

## Build

The Rust planner is built by `cargo` as a static library and linked into
the plugin. The package needs Rust (stable), ROS 2 Jazzy and MoveIt 2
(`moveit_core`).

```sh
mkdir -p ~/ws/src && ln -s "$PWD" ~/ws/src/robot_manipulation_moveit
cd ~/ws && colcon build --packages-select robot_manipulation_moveit
source install/setup.bash
```

It can be built without colcon too:

```sh
cmake -S . -B build -DCMAKE_INSTALL_PREFIX=$HOME/rm && cmake --build build && cmake --install build
source $HOME/rm/share/robot_manipulation_moveit/local_setup.bash
```

## Use

Add the pipeline to the MoveIt configuration. One way is to copy
`config/robot_manipulation_planning.yaml` into the configuration
package's `config/` folder and name it with `moveit_configs_utils`:

```python
config = (MoveItConfigsBuilder("my_robot")
          .planning_pipelines(pipelines=["ompl", "robot_manipulation"])
          .to_moveit_configs())
```

The other is to add it to the parameters without copying the file, as
`bench/moveit/moveit_bench.py` does:

```python
params = config.to_dict()
params["robot_manipulation"] = yaml.safe_load(open(
    get_package_share_directory("robot_manipulation_moveit") + "/config/robot_manipulation_planning.yaml"))
params["planning_pipelines"]["pipeline_names"].append("robot_manipulation")
```

Then ask for the pipeline:
`planning_pipeline: robot_manipulation` in `moveit_py`'s
`PlanRequestParameters`, or
`setPlanningPipelineId("robot_manipulation")` on a `MoveGroupInterface`.

`bench/moveit/moveit_bench.py` plans through it with
`PIPELINE=robot_manipulation`; the results are in the top-level README,
under "Inside MoveIt 2".
