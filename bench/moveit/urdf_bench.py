"""MoveIt 2 side of the benchmark for any URDF arm (see README.md, "Any URDF").

The queries file (from `cargo run --example urdf_bench -- queries`) names the
URDF, the arm's base and tip links and joints, and the link pairs this crate
checks for self-collision. From those this script builds a MoveIt
configuration on the fly: the URDF with its mesh paths made absolute, an SRDF
whose group is the chain from base to tip and whose disabled collisions are
every other link pair (so both planners check the same pairs), OMPL with
RRTConnect, and the URDF's velocity limits.

python3.12 urdf_bench.py filter QUERIES.json      # mark moveit_valid in place
python3.12 urdf_bench.py plan QUERIES.json OUT.json [planner_id] [timeout_s]
python3.12 urdf_bench.py validate QUERIES.json RESULTS.json [step_rad]
python3.12 urdf_bench.py states STATES.json               # free-space agreement
python3.12 urdf_bench.py moveit-queries STATES.json OUT.json [N]  # MoveIt-free pairs
"""
import itertools
import json
import math
import os
import re
import sys
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Pose
from moveit.core.robot_state import RobotState
from moveit.planning import MoveItPy
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive

GROUP = "arm"


def absolute_meshes(urdf_path):
    """The URDF text with every mesh filename a file:// path."""
    text = open(urdf_path).read()
    here = os.path.dirname(urdf_path)

    def resolve(m):
        name = m.group(1)
        if name.startswith("file://"):
            return m.group(0)
        if name.startswith("package://"):
            rest = name[len("package://"):].split("/", 1)[1]
            # the package is the URDF's folder or one above it
            for root in (here, os.path.dirname(here)):
                if os.path.exists(os.path.join(root, rest)):
                    return f'filename="file://{os.path.join(root, rest)}"'
            raise FileNotFoundError(name)
        return f'filename="file://{os.path.normpath(os.path.join(here, name))}"'

    return re.sub(r'filename="([^"]+)"', resolve, text)


def srdf(doc, urdf_text):
    """A group from base to tip; every link pair this crate does not check
    is disabled (adjacent ones included)."""
    robot = ET.fromstring(urdf_text)
    links = [l.get("name") for l in robot.findall("link")]
    checked = {tuple(sorted(p)) for p in doc["checked_pairs"]}
    lines = [f'<robot name="{robot.get("name")}">',
             f'  <group name="{GROUP}"><chain base_link="{doc["base"]}" tip_link="{doc["tip"]}"/></group>']
    for a, b in itertools.combinations(sorted(links), 2):
        if (a, b) not in checked:
            lines.append(f'  <disable_collisions link1="{a}" link2="{b}" reason="Never"/>')
    lines.append("</robot>")
    return "\n".join(lines)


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


def totg(trajectory):
    """MoveIt's time parameterization, sampled every DENSE_DT."""
    trajectory.apply_totg_time_parameterization(1.0, 1.0, path_tolerance=0.1,
                                                resample_dt=DENSE_DT, min_angle_change=0.001)


def samples_collide(psm, model, points, check):
    """Whether a 0.1 s sample of the trajectory collides (ValidateSolution)."""
    every = round(0.1 / DENSE_DT)
    return any(check(p) for p in points[::every] + points[-1:])


def start(doc):
    urdf_text = absolute_meshes(doc["urdf"])
    robot = ET.fromstring(urdf_text)
    # the Panda configuration's OMPL, pipelines and request settings,
    # with the group renamed and this robot's limits
    cfg = (MoveItConfigsBuilder("moveit_resources_panda")
           .moveit_cpp(file_path=os.path.join(os.path.dirname(os.path.abspath(__file__)), "moveit_cpp.yaml"))
           .to_moveit_configs()).to_dict()
    ompl = {k: v for k, v in cfg["ompl"].items() if not k.startswith("panda") and k != "hand"}
    ompl[GROUP] = dict(cfg["ompl"]["panda_arm"])
    if os.environ.get("LVSF"):
        ompl[GROUP]["longest_valid_segment_fraction"] = float(os.environ["LVSF"])
    if DENSE:
        # the time parameterization is run by `plan` (see DENSE_DT)
        ompl["response_adapters"] = [a for a in ompl["response_adapters"]
                                     if not a.endswith("AddTimeOptimalParameterization")]
    limits = {}
    for j in robot.findall("joint"):
        lim = j.find("limit")
        if lim is not None and j.get("type") in ("revolute", "prismatic"):
            v = float(lim.get("velocity", "1"))
            # the URDF gives no acceleration: MoveIt's time parameterization
            # needs one (durations are not compared)
            limits[j.get("name")] = {"has_velocity_limits": True, "max_velocity": v,
                                     "has_acceleration_limits": True, "max_acceleration": 5.0 * v}
    cfg.update({
        "robot_description": urdf_text,
        "robot_description_semantic": srdf(doc, urdf_text),
        "robot_description_planning": {"joint_limits": limits},
        "planning_pipelines": {"pipeline_names": ["ompl"]},
        "ompl": ompl,
    })
    for k in ("pilz_industrial_motion_planner", "stomp", "chomp", "moveit_simple_controller_manager",
              "robot_description_kinematics"):
        cfg.pop(k, None)
    m = MoveItPy(node_name="urdf_bench", config_dict=cfg)
    return m, m.get_robot_model(), m.get_planning_scene_monitor()


def set_scene(psm, doc, scene):
    with psm.read_write() as ps:
        ps.remove_all_collision_objects()
        for k, b in enumerate(scene["boxes"]):
            co = CollisionObject()
            co.header.frame_id = doc["base"]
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
            # links this crate does not model (the rest of a humanoid) do
            # not meet the obstacles either
            for link in (l.get("name") for l in ET.parse(doc["urdf"]).getroot().findall("link")):
                if link not in doc["links"]:
                    ps.allowed_collision_matrix.set_entry(co.id, link, True)
        ps.current_state.update()


def state(model, doc, q):
    s = RobotState(model)
    s.set_to_default_values()
    # the group's joints are the chain's, in the same order
    s.set_joint_group_positions(GROUP, q)
    s.update()
    return s


def colliding(psm, model, doc, q):
    with psm.read_only() as ps:
        return ps.is_state_colliding(state(model, doc, q), GROUP, False)


def scenes_of(doc):
    return {s["name"]: s for s in doc["scenes"]}


def filter_queries(path):
    doc = json.load(open(path))
    m, model, psm = start(doc)
    scenes, current = scenes_of(doc), None
    for q in sorted(doc["queries"], key=lambda q: q["scene"]):
        if q["scene"] != current:
            current = q["scene"]
            set_scene(psm, doc, scenes[current])
        q["moveit_valid"] = not (colliding(psm, model, doc, q["start"])
                                 or colliding(psm, model, doc, q["goal"]))
    json.dump(doc, open(path, "w"), indent=1)
    ok = sum(q["moveit_valid"] for q in doc["queries"])
    print(f"{ok}/{len(doc['queries'])} queries are free in MoveIt's mesh model too")
    os._exit(0)


def states(path):
    """MoveIt's verdict on the random states, and the free-space agreement."""
    doc = json.load(open(path))
    m, model, psm = start(doc)
    scenes, current = scenes_of(doc), None
    for r in sorted(doc["states"], key=lambda r: r["scene"]):
        if r["scene"] != current:
            current = r["scene"]
            set_scene(psm, doc, scenes[current])
        r["moveit_free"] = not colliding(psm, model, doc, r["q"])
    json.dump(doc, open(path, "w"))
    for name in scenes:
        rs = [r for r in doc["states"] if r["scene"] == name]
        mf = [r for r in rs if r["moveit_free"]]
        both = sum(r["ours_free"] for r in mf)
        extra = sum(r["ours_free"] and not r["moveit_free"] for r in rs)
        print(f"{name}: MoveIt free {len(mf)}/{len(rs)}, of which free here {both} "
              f"({100 * both / max(len(mf), 1):.1f} %); free here but not in MoveIt: {extra}")
    os._exit(0)


def moveit_queries(states_path, out, n=100):
    """Queries from states MoveIt finds free (consecutive pairs per scene)."""
    doc = json.load(open(states_path))
    qs = []
    for s in doc["scenes"]:
        free = [r for r in doc["states"] if r["scene"] == s["name"] and r["moveit_free"]]
        qs += [{"scene": s["name"], "start": a["q"], "goal": b["q"], "moveit_valid": True,
                "ours_free": a["ours_free"] and b["ours_free"]}
               for a, b in list(zip(free[::2], free[1::2]))[:int(n)]]
    out_doc = {k: v for k, v in doc.items() if k != "states"}
    out_doc["queries"] = qs
    json.dump(out_doc, open(out, "w"), indent=1)
    print(f"{len(qs)} queries; both ends free in this crate's model too: "
          f"{sum(q['ours_free'] for q in qs)}")


def plan(path, out, planner_id="RRTConnectkConfigDefault", timeout_s=5.0):
    from moveit.planning import PlanRequestParameters

    doc = json.load(open(path))
    t = time.perf_counter()
    m, model, psm = start(doc)
    load_s = time.perf_counter() - t
    arm = m.get_planning_component(GROUP)
    params = PlanRequestParameters(m, "")
    params.planning_pipeline = "ompl"
    params.planner_id = planner_id
    params.planning_time = timeout_s
    params.planning_attempts = 1
    params.max_velocity_scaling_factor = 1.0
    params.max_acceleration_scaling_factor = 1.0
    scenes, current, results = scenes_of(doc), None, []
    for i, q in enumerate(doc["queries"]):
        if not q.get("moveit_valid", True):
            continue
        if q["scene"] != current:
            current = q["scene"]
            set_scene(psm, doc, scenes[current])
        arm.set_start_state(robot_state=state(model, doc, q["start"]))
        arm.set_goal_state(robot_state=state(model, doc, q["goal"]))
        t = time.perf_counter()
        r = arm.plan(single_plan_parameters=params)
        if r and DENSE:
            totg(r.trajectory)
        # timed: planning and the time parameterization, as MoveIt's own
        # pipeline does them; the Python check of the 0.1 s samples below
        # (in MoveIt, ValidateSolution in C++) is left out
        dt = time.perf_counter() - t
        ok, wps, dur = bool(r), None, None
        if r:
            msg = r.trajectory.get_robot_trajectory_msg().joint_trajectory
            idx = [msg.joint_names.index(n) for n in doc["joints"]]
            wps = [[p.positions[k] for k in idx] for p in msg.points]
            dur = r.trajectory.duration
            if DENSE and samples_collide(psm, model, wps, lambda q: colliding(psm, model, doc, q)):
                ok, wps, dur = False, None, None
        results.append({"index": i, "scene": current, "success": ok, "time_s": dt,
                        "moveit_planning_time_s": r.planning_time, "duration_s": dur,
                        "waypoints": wps})
    json.dump({"planner": planner_id, "timeout_s": timeout_s, "load_s": load_s,
               "results": results}, open(out, "w"))
    os._exit(0)


def validate(path, res_path, step=0.01):
    doc = json.load(open(path))
    res = json.load(open(res_path))
    m, model, psm = start(doc)
    scenes, current = scenes_of(doc), None
    for r in sorted(res["results"], key=lambda r: r["scene"]):
        r.pop("mesh_free", None)
        if not r["success"]:
            continue
        if r["scene"] != current:
            current = r["scene"]
            set_scene(psm, doc, scenes[current])
        hits, total = 0, 0
        w = r["waypoints"]
        for a, b in zip(w, w[1:]):
            n = max(1, math.ceil(max(abs(x - y) for x, y in zip(a, b)) / step))
            for k in range(n + 1):
                q = [x + (y - x) * k / n for x, y in zip(a, b)]
                total += 1
                hits += colliding(psm, model, doc, q)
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
    elif cmd == "states":
        states(*a)
    elif cmd == "moveit-queries":
        moveit_queries(*a)
    elif cmd == "validate":
        validate(a[0], a[1], *(float(x) for x in a[2:3]))
