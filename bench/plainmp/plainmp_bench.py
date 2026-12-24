"""plainmp side of the Panda benchmark (see ../moveit/README.md).

Plans the queries of `panda_bench queries` with plainmp
(https://github.com/HiroIshida/plainmp) and writes results in the format
`moveit_bench.py validate` and `summary.py` read.

python3 plainmp_bench.py QUERIES.json OUT.json [shortcut] [seed]

Run it in an environment with plainmp and without ROS sourced (plainmp's
README warns of crashes with two OMPL installs). It needs the Panda URDF
at ~/.skrobot/franka_description/panda.urdf; the benchmark uses MoveIt's
(`moveit_resources_panda_description`), with package:// paths made absolute.
"""
import json
import sys
import time

import numpy as np
from plainmp.ompl_solver import OMPLSolver, OMPLSolverConfig, set_log_level_none
from plainmp.problem import Problem
from plainmp.psdf import BoxSDF, Pose, UnionSDF
from plainmp.robot_spec import PandaSpec

# plainmp's own benchmark: 0.05 rad between checked states
RESOLUTION = 0.05
TIMEOUT_S = 5.0


def scene_sdf(scene):
    sdfs = []
    for b in scene["boxes"]:
        lo, hi = np.array(b["min"]), np.array(b["max"])
        sdfs.append(BoxSDF(hi - lo, Pose(0.5 * (lo + hi), np.eye(3))))
    # an SDF far away for the empty scene
    if not sdfs:
        sdfs.append(BoxSDF(np.full(3, 0.01), Pose(np.array([0.0, 0.0, -100.0]), np.eye(3))))
    return UnionSDF(sdfs)


def main(path, out, shortcut=False, seed=0):
    doc = json.load(open(path))
    scenes = {s["name"]: s for s in doc["scenes"]}
    spec = PandaSpec()
    lb, ub = spec.angle_bounds()
    csts = {}
    for name, s in scenes.items():
        cst = spec.create_collision_const()
        cst.set_sdf(scene_sdf(s))
        csts[name] = cst
    set_log_level_none()
    np.random.seed(seed)
    solver = OMPLSolver(OMPLSolverConfig(shortcut=shortcut, timeout=TIMEOUT_S))
    res = np.full(7, RESOLUTION)
    results = []
    invalid = 0
    for i, q in enumerate(doc["queries"]):
        if q.get("moveit_valid") is False:
            continue
        cst = csts[q["scene"]]
        start, goal = np.array(q["start"]), np.array(q["goal"])
        ends_free = bool(cst.is_valid(start) and cst.is_valid(goal))
        invalid += not ends_free
        problem = Problem(start, lb, ub, goal, cst, None, res)
        t = time.perf_counter()
        try:
            r = solver.solve(problem)
            ok = r.success
        except Exception as e:  # noqa: BLE001 - a refused query is a failure
            print(f"query {i}: {e}", file=sys.stderr)
            r, ok = None, False
        dt = time.perf_counter() - t
        results.append({
            "index": i,
            "scene": q["scene"],
            "success": bool(ok),
            "time_s": dt,
            "ends_free_in_spheres": ends_free,
            "proposer": "plainmp",
            "duration_s": None,
            "waypoints": [list(map(float, w)) for w in r.traj.numpy()] if ok else None,
        })
    json.dump({"results": results}, open(out, "w"))
    solved = sum(r["success"] for r in results)
    print(f"{solved}/{len(results)} solved; {invalid} with an end in collision in plainmp's spheres")


if __name__ == "__main__":
    main(
        sys.argv[1],
        sys.argv[2],
        shortcut=len(sys.argv) > 3 and sys.argv[3] == "shortcut",
        seed=int(sys.argv[4]) if len(sys.argv) > 4 else 0,
    )
