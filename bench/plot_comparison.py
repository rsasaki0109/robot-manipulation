"""Draws docs/planner_comparison.svg from the benchmark results (README,
"Against MoveIt 2" and "Against plainmp"): each run of each planner as a
dot, median planning time against the share of queries answered with a
path collision-free in MoveIt's check.

python3 bench/plot_comparison.py   # reads target/bench/new_*, pm_*
"""
import json
import statistics

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

B = "target/bench/"
SETS = ["queries", "mq"]
RUNS = {
    "robot_manipulation": [f"new_{{s}}_ours_{k}.json" for k in (0, 1000, 2000)],
    "MoveIt 2 (OMPL RRTConnect)": [f"dense_{{s}}_moveit_{k}.json" for k in (1, 2, 3)],
    "plainmp": [f"pm_{{s}}_default_{k}.json" for k in (0, 1, 2)],
}
# reference palette, slots 1-3 (validated all-pairs for scatter)
COLOR = {
    "robot_manipulation": "#257de0",
    "MoveIt 2 (OMPL RRTConnect)": "#f47230",
    "plainmp": "#00b894",
}
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"


def load(f):
    return json.load(open(B + f))["results"]


def point(rs):
    ok = [r for r in rs if r["success"]]
    t = statistics.median(r["time_s"] * 1000 for r in ok)
    free = sum(1 for r in ok if r.get("mesh_free"))
    return t, 100.0 * free / len(rs)


fig, axes = plt.subplots(1, 2, figsize=(9.6, 4.2), sharey=True)
for ax, (title, blocked_only) in zip(
    axes, [("All queries (2 sets × 300)", False), ("Straight path blocked (74 + 80)", True)]
):
    for name, files in RUNS.items():
        pts = []
        for s in SETS:
            ours = load(f"new_{s}_ours_0.json")
            blocked = {r["index"] for r in ours if r["proposer"] == "rrt_connect"}
            for f in files:
                rs = load(f.format(s=s))
                if blocked_only:
                    rs = [r for r in rs if r["index"] in blocked]
                pts.append(point(rs))
        xs, ys = zip(*pts)
        ax.scatter(xs, ys, s=46, color=COLOR[name], edgecolor="white", linewidth=1.5,
                   zorder=3, label=name)
        # direct label beside the cluster
        x, y = statistics.median(xs), statistics.median(ys)
        short = name.split(" (")[0]
        if short.startswith("MoveIt"):
            off, ha = (-14, 0), "right"
        else:
            off, ha = (0, -16 if y > 97 else 11), "center"
        ax.annotate(short, (x, y), xytext=off, textcoords="offset points",
                    ha=ha, va="center", fontsize=9, color=TEXT)
    ax.set_xscale("log")
    ax.set_xticks([0.1, 1, 10])
    ax.set_xticklabels(["0.1", "1", "10"])
    ax.set_xlim(0.04, 60)
    ax.set_ylim(30, 104)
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
fig.legend(handles, labels, loc="upper center", ncol=3, fontsize=8.5, frameon=False,
           labelcolor=TEXT, bbox_to_anchor=(0.5, 1.0))
fig.text(0.01, 0.01,
         "Franka Panda, 3 scenes; each dot one run of one query set; paths checked with "
         "MoveIt's collision checker (meshes, 0.01 rad). Up and left is better.",
         fontsize=7.5, color=TEXT2)
fig.tight_layout(rect=(0, 0.04, 1, 0.92))
fig.savefig("docs/planner_comparison.svg", facecolor="white")
fig.savefig("/tmp/claude-0/s/185512193753/scratchpad/planner_comparison.png", dpi=110,
            facecolor="white")
