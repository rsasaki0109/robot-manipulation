"""MoveIt 2 side of the Panda benchmark (see README.md).

python3.12 moveit_bench.py filter QUERIES.json      # mark moveit_valid in place
python3.12 moveit_bench.py plan QUERIES.json OUT.json [planner_id] [timeout_s]
python3.12 moveit_bench.py validate QUERIES.json RESULTS.json [step_rad]  # mesh-check paths
python3.12 moveit_bench.py states STATES.json QUERIES.json     # free-space agreement
python3.12 moveit_bench.py moveit-queries STATES.json QUERIES.json OUT.json  # MoveIt-free pairs
"""
import json
import math
import os
import sys
import time

from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

GROUP = "panda_arm"
HERE = os.path.dirname(os.path.abspath(__file__))

# MoveIt's pipeline ends with a time parameterization (TOTG) that blends
# the path's corners (up to 0.1 rad off the path the planner checked) and
# samples the result every 0.1 s, then checks those samples
# (ValidateSolution) and fails the plan if one collides. A path checked by
# straight lines between 0.1 s samples does not follow the blended
# corners: it can report collisions the trajectory does not have (on a
# fast arm) and miss ones it has. So by default the same parameterization
# (MoveIt's defaults) is run after planning and sampled every DENSE_DT;
# every 0.1 s sample is checked as ValidateSolution checks it (a collision
# fails the plan); planning and the parameterization are timed, not the
# Python check of the samples; the dense samples are returned.
# `SPARSE=1` keeps MoveIt's own pipeline and output instead.
DENSE = not os.environ.get("SPARSE")
DENSE_DT = 0.005
# `PIPELINE=robot_manipulation` plans through MoveIt with this crate's
# planner plugin (ros/robot_manipulation_moveit, installed and on
# AMENT_PREFIX_PATH) in place of OMPL: MoveIt's pipeline, its request
# adapters and its ValidateSolution, with the plugin's own trajectory
# (timed on the path it checked, sampled every 5 ms), so neither TOTG nor
# the check below is added.
PIPELINE = os.environ.get("PIPELINE", "ompl")
RM = PIPELINE == "robot_manipulation"
# `POSE=1`: the goal is the pose of panda_hand at the query's goal
# (moveit_py's pose goal: a position within 1 mm and an orientation within
# 0.01 rad about each axis), not the joints; the planner chooses the joints
# (OMPL samples them with MoveIt's IK, the plugin with this crate's).
POSE = bool(os.environ.get("POSE"))


def totg(trajectory):
    """MoveIt's time parameterization, sampled every DENSE_DT."""
    trajectory.apply_totg_time_parameterization(1.0, 1.0, path_tolerance=0.1,
                                                resample_dt=DENSE_DT, min_angle_change=0.001)


def samples_collide(psm, model, points, check):
    """Whether a 0.1 s sample of the trajectory collides (ValidateSolution)."""
    every = round(0.1 / DENSE_DT)
    return any(check(p) for p in points[::every] + points[-1:])


def start():
    cfg = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .moveit_cpp(file_path=os.path.join(HERE, "moveit_cpp.yaml"))
        .to_moveit_configs()
    ).to_dict()
    # `LVSF`: OMPL's edge-check resolution for the arm, as a fraction of
    # the state space's extent (MoveIt's default 0.005 when unset)
    if os.environ.get("LVSF"):
        cfg["ompl"]["panda_arm"]["longest_valid_segment_fraction"] = float(os.environ["LVSF"])
    if RM:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("robot_manipulation_moveit")
        cfg["robot_manipulation"] = yaml.safe_load(
            open(os.path.join(share, "config", "robot_manipulation_planning.yaml")))
        cfg["planning_pipelines"]["pipeline_names"] = ["robot_manipulation"]
        cfg["default_planning_pipeline"] = "robot_manipulation"
    if DENSE:
        # the time parameterization is run by `plan` (see DENSE_DT)
        cfg["ompl"]["response_adapters"] = [
            a for a in cfg["ompl"]["response_adapters"]
            if not a.endswith("AddTimeOptimalParameterization")]
    m = MoveItPy(node_name="panda_bench", config_dict=cfg)
    return m, m.get_robot_model(), m.get_planning_scene_monitor()


def set_scene(psm, scene):
    with psm.read_write() as ps:
        ps.remove_all_collision_objects()
        for k, b in enumerate(scene["boxes"]):
            co = CollisionObject()
            co.header.frame_id = "panda_link0"
            co.id = f"box{k}"
            prim = SolidPrimitive()
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [hi - lo for lo, hi in zip(b["min"], b["max"])]
            pose = Pose()
            c = [(lo + hi) / 2 for lo, hi in zip(b["min"], b["max"])]
            pose.position.x, pose.position.y, pose.position.z = c
            pose.orientation.w = 1.0
            co.primitives.append(prim)
            co.primitive_poses.append(pose)
            co.operation = CollisionObject.ADD
            ps.apply_collision_object(co)
        ps.current_state.update()


def state(model, q):
    s = RobotState(model)
    s.set_to_default_values()
    s.set_joint_group_positions(GROUP, q)
    s.update()
    return s


def colliding(psm, model, q):
    with psm.read_only() as ps:
        return ps.is_state_colliding(state(model, q), GROUP, False)


def by_scene(doc):
    return {s["name"]: s for s in doc["scenes"]}


def states(path, queries_path):
    """MoveIt's verdict on the random states, and the free-space agreement."""
    doc = json.load(open(path))
    scenes = by_scene(json.load(open(queries_path)))
    m, model, psm = start()
    current = None
    for r in sorted(doc["states"], key=lambda r: r["scene"]):
        if r["scene"] != current:
            current = r["scene"]
            set_scene(psm, scenes[current])
        r["moveit_free"] = not colliding(psm, model, r["q"])
    json.dump(doc, open(path, "w"))
    for name in scenes:
        rs = [r for r in doc["states"] if r["scene"] == name]
        mf = [r for r in rs if r["moveit_free"]]
        both = sum(r["ours_free"] for r in mf)
        extra = sum(r["ours_free"] and not r["moveit_free"] for r in rs)
        print(f"{name}: MoveIt free {len(mf)}/{len(rs)}, of which free here {both} "
              f"({100 * both / max(len(mf), 1):.0f} %); free here but not in MoveIt: {extra}")
    os._exit(0)


def moveit_queries(states_path, queries_path, out, n=100):
    """Queries from states MoveIt finds free (consecutive pairs per scene),
    to measure what the conservative capsules cost."""
    states = json.load(open(states_path))["states"]
    doc = json.load(open(queries_path))
    qs = []
    for s in doc["scenes"]:
        free = [r["q"] for r in states if r["scene"] == s["name"] and r["moveit_free"]]
        qs += [{"scene": s["name"], "start": a, "goal": b, "moveit_valid": True}
               for a, b in list(zip(free[::2], free[1::2]))[:n]]
    json.dump({"scenes": doc["scenes"], "queries": qs}, open(out, "w"), indent=1)


def filter_queries(path):
    doc = json.load(open(path))
    m, model, psm = start()
    scenes = by_scene(doc)
    current = None
    for q in doc["queries"]:
        if q["scene"] != current:
            current = q["scene"]
            set_scene(psm, scenes[current])
        q["moveit_valid"] = not (
            colliding(psm, model, q["start"]) or colliding(psm, model, q["goal"])
        )
    json.dump(doc, open(path, "w"), indent=1)
    ok = sum(q["moveit_valid"] for q in doc["queries"])
    print(f"{ok}/{len(doc['queries'])} queries are free in MoveIt's mesh model too")
    os._exit(0)


def plan(path, out, planner_id="RRTConnectkConfigDefault", timeout_s=5.0):
    from moveit.planning import PlanRequestParameters

    doc = json.load(open(path))
    m, model, psm = start()
    arm = m.get_planning_component(GROUP)
    params = PlanRequestParameters(m, "")
    params.planning_pipeline = PIPELINE
    params.planner_id = "robot_manipulation" if RM else planner_id
    params.planning_time = timeout_s
    params.planning_attempts = 1
    params.max_velocity_scaling_factor = 1.0
    params.max_acceleration_scaling_factor = 1.0
    scenes = by_scene(doc)
    current = None
    results = []
    for i, q in enumerate(doc["queries"]):
        if not q.get("moveit_valid", True):
            continue
        if q["scene"] != current:
            current = q["scene"]
            set_scene(psm, scenes[current])
        arm.set_start_state(robot_state=state(model, q["start"]))
        if POSE:
            from geometry_msgs.msg import PoseStamped
            target = PoseStamped()
            target.header.frame_id = "panda_link0"
            target.pose = state(model, q["goal"]).get_pose("panda_hand")
            arm.set_goal_state(pose_stamped_msg=target, pose_link="panda_hand")
        else:
            arm.set_goal_state(robot_state=state(model, q["goal"]))
        t = time.perf_counter()
        r = arm.plan(single_plan_parameters=params)
        if r and DENSE and not RM:
            totg(r.trajectory)
        # timed: planning and the time parameterization, as MoveIt's own
        # pipeline does them; the Python check of the 0.1 s samples below
        # (in MoveIt, ValidateSolution in C++) is left out
        dt = time.perf_counter() - t
        ok, wps, dur = bool(r), None, None
        if r:
            msg = r.trajectory.get_robot_trajectory_msg().joint_trajectory
            idx = [msg.joint_names.index(f"panda_joint{k}") for k in range(1, 8)]
            wps = [[p.positions[k] for k in idx] for p in msg.points]
            dur = r.trajectory.duration
            if DENSE and not RM and samples_collide(psm, model, wps, lambda q: colliding(psm, model, q)):
                ok, wps, dur = False, None, None
        pose_err = None
        if POSE and wps:
            import numpy as np
            a = state(model, wps[-1]).get_global_link_transform("panda_hand")
            b = state(model, q["goal"]).get_global_link_transform("panda_hand")
            rot = a[:3, :3].T @ b[:3, :3]
            angle = math.acos(max(-1.0, min(1.0, (np.trace(rot) - 1) / 2)))
            pose_err = [float(np.linalg.norm(a[:3, 3] - b[:3, 3])), angle]
        results.append(
            {"index": i, "scene": current, "success": ok, "time_s": dt,
             "moveit_planning_time_s": r.planning_time, "duration_s": dur, "waypoints": wps,
             "pose_error": pose_err}
        )
    json.dump({"planner": "robot_manipulation" if RM else planner_id, "timeout_s": timeout_s, "results": results}, open(out, "w"))
    os._exit(0)  # skip rclcpp teardown, which can crash after the work is done


def validate(path, res_path, step=0.01):
    doc = json.load(open(path))
    res = json.load(open(res_path))
    m, model, psm = start()
    scenes = by_scene(doc)
    current = None
    for r in sorted(res["results"], key=lambda r: r["scene"]):
        r.pop("mesh_free", None)
        if not r["success"]:
            continue
        if r["scene"] != current:
            current = r["scene"]
            set_scene(psm, scenes[current])
        hits, total = 0, 0
        w = r["waypoints"]
        for a, b in zip(w, w[1:]):
            n = max(1, math.ceil(max(abs(x - y) for x, y in zip(a, b)) / step))
            for k in range(n + 1):
                q = [x + (y - x) * k / n for x, y in zip(a, b)]
                total += 1
                hits += colliding(psm, model, q)
        r["mesh_free"] = hits == 0
        r["colliding_states"] = [hits, total]
    json.dump(res, open(res_path, "w"))
    ok = [r for r in res["results"] if r["success"]]
    print(f"{sum(r['mesh_free'] for r in ok)}/{len(ok)} paths free in MoveIt's mesh model")
    os._exit(0)


if __name__ == "__main__":
    cmd, *a = sys.argv[1:]
    if cmd == "filter":
        filter_queries(*a)
    elif cmd == "plan":
        plan(a[0], a[1], *(a[2:3]), *(float(x) for x in a[3:4]))
    elif cmd == "moveit-queries":
        moveit_queries(*a)
    elif cmd == "states":
        states(*a)
    elif cmd == "validate":
        validate(a[0], a[1], *(float(x) for x in a[2:3]))
