"""MoveIt 2 side of the two-arm benchmark (see README.md, "Two arms").

python3.12 dual_bench.py filter QUERIES.json        # mark moveit_valid in place
python3.12 dual_bench.py plan QUERIES.json OUT.json [planner_id] [timeout_s]
python3.12 dual_bench.py validate QUERIES.json RESULTS.json [step_rad]

The robot is two moveit_resources_panda arms (each with its hand), every
link and joint prefixed arm0_ / arm1_, standing on a fixed `world` link at
the bases the queries give. The SRDF has one group per arm (a chain to
panda_link8, as panda_arm) and both_arms, their union: 14 joints. Its
disabled pairs are the Panda's own, for each arm; nothing between the two
arms is disabled. OMPL plans both_arms with MoveIt's defaults.

As in moveit_bench.py, the time parameterization (TOTG, MoveIt's
defaults) is run after planning and timed with it; its samples every
0.1 s are checked as ValidateSolution checks them (a collision fails the
plan), and the samples every 5 ms are returned for `validate`.
"""
import json
import math
import os
import sys
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

HERE = os.path.dirname(os.path.abspath(__file__))
GROUP = "both_arms"
PREFIX = ("arm0_", "arm1_")
JOINTS = [f"{p}panda_joint{k}" for p in PREFIX for k in range(1, 8)]
DENSE_DT = 0.005
# `RAW=1`: keep OMPL's path as it planned it (its vertices, straight
# between them), with no time parameterization, to tell where a
# collision comes from: the planner's edge checks or the parameterization
RAW = bool(os.environ.get("RAW"))


def dual_urdf(urdf, bases_y):
    root = ET.fromstring(urdf)
    arm = list(root)
    root.clear()
    root.set("name", "dual_panda")
    ET.SubElement(root, "link", name="world")
    for p, y in zip(PREFIX, bases_y):
        for el in arm:
            el = ET.fromstring(ET.tostring(el))
            if el.tag in ("link", "joint"):
                el.set("name", p + el.get("name"))
            for tag in ("parent", "child"):
                for sub in el.iter(tag):
                    sub.set("link", p + sub.get("link"))
            for sub in el.iter("mimic"):
                sub.set("joint", p + sub.get("joint"))
            root.append(el)
        j = ET.SubElement(root, "joint", name=f"{p}base", type="fixed")
        ET.SubElement(j, "parent", link="world")
        ET.SubElement(j, "child", link=f"{p}panda_link0")
        ET.SubElement(j, "origin", xyz=f"0 {y} 0", rpy="0 0 0")
    return ET.tostring(root, encoding="unicode")


def dual_srdf(srdf):
    src = ET.fromstring(srdf)
    root = ET.Element("robot", name="dual_panda")
    for p in PREFIX:
        g = ET.SubElement(root, "group", name=f"{p}arm")
        ET.SubElement(g, "chain", base_link=f"{p}panda_link0", tip_link=f"{p}panda_link8")
    g = ET.SubElement(root, "group", name=GROUP)
    for p in PREFIX:
        ET.SubElement(g, "group", name=f"{p}arm")
    for p in PREFIX:
        for d in src.iter("disable_collisions"):
            ET.SubElement(root, "disable_collisions", link1=p + d.get("link1"),
                          link2=p + d.get("link2"), reason=d.get("reason"))
    return ET.tostring(root, encoding="unicode")


def start(bases_y):
    cfg = (
        MoveItConfigsBuilder("moveit_resources_panda")
        .moveit_cpp(file_path=os.path.join(HERE, "moveit_cpp.yaml"))
        .to_moveit_configs()
    ).to_dict()
    cfg["robot_description"] = dual_urdf(cfg["robot_description"], bases_y)
    cfg["robot_description_semantic"] = dual_srdf(cfg["robot_description_semantic"])
    cfg.pop("robot_description_kinematics")  # joint goals only: no IK
    lim = cfg["robot_description_planning"]["joint_limits"]
    cfg["robot_description_planning"]["joint_limits"] = {p + k: dict(v) for p in PREFIX for k, v in lim.items()}
    configs = cfg["ompl"]["panda_arm"]
    # `LVSF`: OMPL's edge-check resolution, as a fraction of the state
    # space's extent (MoveIt's default 0.005 when unset)
    if os.environ.get("LVSF"):
        configs = dict(configs, longest_valid_segment_fraction=float(os.environ["LVSF"]))
    for g in ("panda_arm", "panda_arm_hand", "hand"):
        cfg["ompl"].pop(g, None)
    for g in (GROUP, *(f"{p}arm" for p in PREFIX)):
        cfg["ompl"][g] = json.loads(json.dumps(configs))  # no shared objects: the params file has no YAML aliases
    # the time parameterization is run by `plan`
    cfg["ompl"]["response_adapters"] = [
        a for a in cfg["ompl"]["response_adapters"] if not a.endswith("AddTimeOptimalParameterization")]
    # nothing is executed: no controllers
    for k in ("moveit_simple_controller_manager", "moveit_controller_manager", "trajectory_execution"):
        cfg.pop(k, None)
    cfg["moveit_manage_controllers"] = False
    m = MoveItPy(node_name="dual_bench", config_dict=cfg)
    return m, m.get_robot_model(), m.get_planning_scene_monitor()


def set_scene(psm, boxes):
    with psm.read_write() as ps:
        ps.remove_all_collision_objects()
        for k, b in enumerate(boxes):
            co = CollisionObject()
            co.header.frame_id = "world"
            co.id = f"box{k}"
            prim = SolidPrimitive()
            prim.type = SolidPrimitive.BOX
            prim.dimensions = [hi - lo for lo, hi in zip(b["min"], b["max"])]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = [(lo + hi) / 2 for lo, hi in zip(b["min"], b["max"])]
            pose.orientation.w = 1.0
            co.primitives.append(prim)
            co.primitive_poses.append(pose)
            co.operation = CollisionObject.ADD
            ps.apply_collision_object(co)
        ps.current_state.update()


def state(model, q):
    """q: 14 joints, arm 0's seven then arm 1's."""
    s = RobotState(model)
    s.set_to_default_values()
    s.joint_positions = dict(zip(JOINTS, q))
    s.update()
    return s


def flat(pair):
    return list(pair[0]) + list(pair[1])


def colliding(psm, model, q):
    with psm.read_only() as ps:
        return ps.is_state_colliding(state(model, q), GROUP, False)


def filter_queries(path):
    doc = json.load(open(path))
    m, model, psm = start(doc["bases_y"])
    set_scene(psm, doc["boxes"])
    for q in doc["queries"]:
        q["moveit_valid"] = not (colliding(psm, model, flat(q["start"])) or colliding(psm, model, flat(q["goal"])))
        # would the straight motion of both arms collide in MoveIt's mesh model?
        a, b = flat(q["start"]), flat(q["goal"])
        n = max(1, math.ceil(max(abs(x - y) for x, y in zip(a, b)) / 0.01))
        q["moveit_straight_collides"] = any(
            colliding(psm, model, [x + (y - x) * k / n for x, y in zip(a, b)]) for k in range(n + 1))
    json.dump(doc, open(path, "w"), indent=1)
    ok = [q for q in doc["queries"] if q["moveit_valid"]]
    print(f"{len(ok)}/{len(doc['queries'])} queries are free in MoveIt's mesh model too; "
          f"moving straight collides there in {sum(q['moveit_straight_collides'] for q in ok)}")
    os._exit(0)


def plan(path, out, planner_id="RRTConnectkConfigDefault", timeout_s=5.0):
    from moveit.planning import PlanRequestParameters

    doc = json.load(open(path))
    m, model, psm = start(doc["bases_y"])
    set_scene(psm, doc["boxes"])
    arms = m.get_planning_component(GROUP)
    params = PlanRequestParameters(m, "")
    params.planning_pipeline = "ompl"
    params.planner_id = planner_id
    params.planning_time = timeout_s
    params.planning_attempts = 1
    params.max_velocity_scaling_factor = 1.0
    params.max_acceleration_scaling_factor = 1.0
    results = []
    for i, q in enumerate(doc["queries"]):
        if not q.get("moveit_valid", True):
            continue
        arms.set_start_state(robot_state=state(model, flat(q["start"])))
        arms.set_goal_state(robot_state=state(model, flat(q["goal"])))
        t = time.perf_counter()
        r = arms.plan(single_plan_parameters=params)
        if r and not RAW:
            r.trajectory.apply_totg_time_parameterization(1.0, 1.0, path_tolerance=0.1, resample_dt=DENSE_DT,
                                                          min_angle_change=0.001)
        dt = time.perf_counter() - t
        ok, wps, dur, why = bool(r), None, None, None if r else "no plan"
        if r:
            msg = r.trajectory.get_robot_trajectory_msg().joint_trajectory
            idx = [msg.joint_names.index(j) for j in JOINTS]
            wps = [[p.positions[k] for k in idx] for p in msg.points]
            dur = r.trajectory.duration
            every = round(0.1 / DENSE_DT)
            if not RAW and any(colliding(psm, model, p) for p in wps[::every] + wps[-1:]):
                ok, wps, dur, why = False, None, None, "a 0.1 s sample collides (ValidateSolution)"
        length = sum(max(abs(x - y) for x, y in zip(a, b)) for a, b in zip(wps, wps[1:])) if wps else None
        results.append({"index": i, "success": ok, "time_s": dt, "moveit_planning_time_s": r.planning_time,
                        "duration_s": dur, "length_rad": length, "waypoints": wps, "error": why})
    json.dump({"planner": planner_id, "timeout_s": timeout_s, "results": results}, open(out, "w"))
    ok = sum(r["success"] for r in results)
    print(f"{ok}/{len(results)} planned")
    os._exit(0)


def validate(path, res_path, step=0.01):
    """Checks each path densely (straight between its samples, `step` rad
    apart). The colliding states are checked again without the boxes: a
    state still colliding there has the arms touching each other (or one
    arm itself)."""
    doc = json.load(open(path))
    res = json.load(open(res_path))
    m, model, psm = start(doc["bases_y"])
    set_scene(psm, doc["boxes"])
    hit_states = {}
    for r in res["results"]:
        if not r["success"]:
            continue
        hits, total = [], 0
        w = r["waypoints"]
        for s, (a, b) in enumerate(zip(w, w[1:])):
            n = max(1, math.ceil(max(abs(x - y) for x, y in zip(a, b)) / step))
            for k in range(n + (s == len(w) - 2)):
                q = [x + (y - x) * k / n for x, y in zip(a, b)]
                total += 1
                if colliding(psm, model, q):
                    hits.append(q)
        r["mesh_free"] = not hits
        r["colliding_states"] = [len(hits), total]
        hit_states[r["index"]] = hits
    set_scene(psm, [])
    for r in res["results"]:
        if r["success"]:
            r["arms_touch"] = any(colliding(psm, model, q) for q in hit_states[r["index"]])
    json.dump(res, open(res_path, "w"))
    ok = [r for r in res["results"] if r["success"]]
    print(f"{sum(r['mesh_free'] for r in ok)}/{len(ok)} paths free in MoveIt's mesh model; "
          f"{sum(r['arms_touch'] for r in ok)} with the arms touching")
    os._exit(0)


def totg(path, res_path):
    """Times each path of RESULTS as MoveIt does (TOTG, its defaults, at
    full velocity and acceleration) and stores the duration as
    `totg_duration_s`: to compare paths by one clock."""
    from moveit.core.robot_trajectory import RobotTrajectory
    from moveit_msgs.msg import RobotTrajectory as Msg
    from trajectory_msgs.msg import JointTrajectoryPoint
    doc = json.load(open(path))
    res = json.load(open(res_path))
    m, model, psm = start(doc["bases_y"])
    for r in res["results"]:
        if not r["success"]:
            continue
        msg = Msg()
        msg.joint_trajectory.joint_names = JOINTS
        for k, q in enumerate(r["waypoints"]):
            p = JointTrajectoryPoint()
            p.positions = q
            p.time_from_start.sec = k
            msg.joint_trajectory.points.append(p)
        t = RobotTrajectory(model)
        t.set_robot_trajectory_msg(state(model, r["waypoints"][0]), msg)
        t.joint_model_group_name = GROUP  # TOTG fails without it
        ok = t.apply_totg_time_parameterization(1.0, 1.0, path_tolerance=0.1, resample_dt=0.1,
                                                min_angle_change=0.001)
        r["totg_duration_s"] = t.duration if ok else None
    json.dump(res, open(res_path, "w"))
    os._exit(0)


if __name__ == "__main__":
    cmd, *a = sys.argv[1:]
    if cmd == "filter":
        filter_queries(*a)
    elif cmd == "plan":
        plan(a[0], a[1], *(a[2:3]), *(float(x) for x in a[3:4]))
    elif cmd == "totg":
        totg(*a)
    elif cmd == "validate":
        validate(a[0], a[1], *(float(x) for x in a[2:3]))
