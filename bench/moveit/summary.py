"""Markdown table comparing the two planners' results (see README.md).

python3 summary.py QUERIES.json OURS.json MOVEIT.json
"""
import json
import math
import statistics as st
import sys

queries, ours, moveit = (json.load(open(p)) for p in sys.argv[1:4])
runs = {"robot_manipulation": ours["results"], "MoveIt 2 (OMPL RRTConnect)": moveit["results"]}
# a query is "blocked" when this crate could not take the straight joint path
blocked = {r["index"] for r in ours["results"] if r.get("proposer") not in (None, "direct_joint")}
show_blocked = "--no-blocked" not in sys.argv


def length(w):
    return sum(math.dist(a, b) for a, b in zip(w, w[1:]))


def pct(xs, p):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, math.ceil(p * len(xs)) - 1)]


def row(name, rs, label):
    ok = [r for r in rs if r["success"]]
    if not ok:
        return f"| {label} | {name} | 0/{len(rs)} | | | | |"
    t = [r["time_s"] * 1e3 for r in ok]
    free = sum(r.get("mesh_free", False) for r in ok)
    lens = [length(r["waypoints"]) for r in ok]
    return (f"| {label} | {name} | {len(ok)}/{len(rs)} | {st.median(t):.2f} | {pct(t, 0.95):.2f} | "
            f"{st.median(lens):.2f} | {free}/{len(ok)} |")


print("| queries | planner | solved | median ms | p95 ms | median path (rad) | collision-free (mesh, 0.01 rad) |")
print("|---|---|---|---|---|---|---|")
scenes = [s["name"] for s in queries["scenes"]]
groups = [(s, lambda r, s=s: r["scene"] == s) for s in scenes] + [("all", lambda r: True)]
if show_blocked:
    groups.append(("straight path blocked", lambda r: r["index"] in blocked))
for label, pick in groups:
    for name, rs in runs.items():
        print(row(name, [r for r in rs if pick(r)], label))
mv = [r["moveit_planning_time_s"] * 1e3 for r in moveit["results"] if r["success"]]
print(f"\nMoveIt's own planning_time: median {st.median(mv):.2f} ms, p95 {pct(mv, 0.95):.2f} ms "
      f"(the table times the whole plan() call).")
