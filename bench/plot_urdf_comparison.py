"""Draws docs/urdf_comparison.svg from the URDF benchmark results (README,
"Against MoveIt on these URDFs"): each run of each planner on each query
set as a dot, median planning time against the share of queries answered
with a path collision-free in MoveIt's check. Same encoding as
docs/planner_comparison.svg.

python3 bench/plot_urdf_comparison.py   # reads target/ubench/{so101,x2}_*
"""
import json
import statistics

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

B = "target/ubench/"
ROBOTS = [("so101", "SO-101 (5 joints)"), ("x2", "AgiBot X2 Ultra, left arm (7 joints)")]
# query set -> (ours runs, MoveIt runs); sets: sampled free here, sampled
# free in MoveIt, three thin shelves
RUNS = {
    "robot_manipulation": ["q_g0", "q_g1000", "mq_g0", "mq_g1000", "sh_n0", "sh_n1000"],
    "MoveIt 2 (OMPL RRTConnect)": ["dense_q_1", "dense_q_2", "dense_mq_1", "dense_mq_2",
                                   "dense_sh_1", "dense_sh_2"],
}
SHELVES = {"sh_n0", "sh_n1000", "dense_sh_1", "dense_sh_2"}
COLOR = {"robot_manipulation": "#257de0", "MoveIt 2 (OMPL RRTConnect)": "#f47230"}
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"


def point(rs):
    ok = [r for r in rs if r["success"]]
    t = statistics.median(r["time_s"] * 1000 for r in ok)
    return t, 100.0 * sum(1 for r in ok if r.get("mesh_free")) / len(rs)


fig, axes = plt.subplots(1, 2, figsize=(9.6, 4.0), sharey=True)
for ax, (robot, title) in zip(axes, ROBOTS):
    for name, files in RUNS.items():
        for marker, group in [("o", [f for f in files if f not in SHELVES]),
                              ("s", [f for f in files if f in SHELVES])]:
            pts = [point(json.load(open(f"{B}{robot}_{f}.json"))["results"]) for f in group]
            xs, ys = zip(*pts)
            ax.scatter(xs, ys, s=46, marker=marker, color=COLOR[name], edgecolor="white",
                       linewidth=1.5, zorder=3,
                       label=f"{name.split(' (')[0]}, {'shelves' if marker == 's' else 'free space and post'}")
        allp = [point(json.load(open(f"{B}{robot}_{f}.json"))["results"]) for f in files]
        x = statistics.median(p[0] for p in allp)
        y = min(p[1] for p in allp)
        short = name.split(" (")[0]
        ax.annotate(short, (x, y), xytext=(0, -13), textcoords="offset points",
                    ha="center", va="center", fontsize=9, color=TEXT)
    ax.set_xscale("log")
    ax.set_xticks([1, 3, 10, 30])
    ax.set_xticklabels(["1", "3", "10", "30"])
    ax.set_xlim(0.7, 60)
    ax.set_ylim(68, 102)
    ax.set_title(title, fontsize=10, color=TEXT, loc="left")
    ax.set_xlabel("median planning time (ms, log scale)", fontsize=9, color=TEXT2)
    ax.grid(True, which="major", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=TEXT2, labelsize=8)
axes[0].set_ylabel("queries with a collision-free path (%)", fontsize=9, color=TEXT2)
handles, labels = axes[0].get_legend_handles_labels()
fig.legend(handles, labels, loc="upper center", ncol=2, fontsize=8.5, frameon=False,
           labelcolor=TEXT, bbox_to_anchor=(0.5, 1.0))
fig.text(0.01, 0.01,
         "Any URDF: circles are free space and a post (queries sampled free in either model), "
         "squares three thin shelves; each dot one run of 100-200 queries;\npaths checked with "
         "MoveIt's collision checker (meshes, 0.01 rad). Up and left is better.",
         fontsize=7.5, color=TEXT2)
fig.tight_layout(rect=(0, 0.07, 1, 0.88))
fig.savefig("docs/urdf_comparison.svg", facecolor="white")
fig.savefig("/tmp/claude-0/s/185512193753/scratchpad/urdf_comparison.png", dpi=110,
            facecolor="white")
