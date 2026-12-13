"""Render docs/hero.gif from the example's trace.

    cargo run --example arm_shared_workspace -- --trace > trace.jsonl
    python3 docs/render_hero.py trace.jsonl docs/hero.gif

Needs matplotlib, numpy and pillow. Every pose drawn comes from the
planner's output; nothing is animated by hand.
"""

import json
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402

BG = "#0d1117"
FG = "#e6edf3"
MUTED = "#7d8590"
GRID = "#30363d"
CLASSICAL = "#f0883e"
LEARNED = "#3fb950"
HAND = "#f85149"
FPS = 25
HOLD_S = 1.6
FLOOR = -0.72


def load(path):
    with open(path) as f:
        lines = [json.loads(line) for line in f if line.strip()]
    return lines[0], lines[1:]


def sphere(c, r, n=14):
    u, v = np.mgrid[0 : 2 * np.pi : n * 1j, 0 : np.pi : (n // 2) * 1j]
    return (
        c[0] + r * np.cos(u) * np.sin(v),
        c[1] + r * np.sin(u) * np.sin(v),
        c[2] + r * np.cos(v),
    )


def main(src, dst):
    meta, frames = load(src)
    sim_end = frames[-1]["t"]
    times = np.arange(0.0, sim_end + 1e-9, 1.0 / FPS)
    times = np.concatenate([times, np.full(int(HOLD_S * FPS), sim_end)])

    def frame_at(t):
        i = min(int(round(t / 0.02)), len(frames) - 1)
        return frames[i]

    panels = [
        (
            "direct",
            "Classical sweep",
            "waits for the hand",
            CLASSICAL,
            meta["direct_end_s"],
        ),
        (
            "selected",
            "Learned via-point, certified",
            "swings under the hand's forecast",
            LEARNED,
            meta["selected_end_s"],
        ),
    ]

    fig = plt.figure(figsize=(9.6, 5.0), dpi=100, facecolor=BG)
    axes = [fig.add_axes([0.0 + 0.5 * k, 0.12, 0.5, 0.67], projection="3d") for k in range(2)]
    for k, (_, title, sub, color, _) in enumerate(panels):
        fig.text(0.25 + 0.5 * k, 0.835, title, color=color, ha="center", fontsize=13, weight="bold")
        fig.text(0.25 + 0.5 * k, 0.8, sub, color=MUTED, ha="center", fontsize=9.5)
    bar_ax = fig.add_axes([0.06, 0.035, 0.88, 0.075], facecolor=BG)
    fig.text(
        0.5,
        0.945,
        "Planning against the hand's future, not its present",
        color=FG,
        ha="center",
        fontsize=15,
        weight="bold",
    )
    fig.text(
        0.5,
        0.905,
        "hand forecast to withdraw at t = 2.0 s  ·  every motion retimed and certified against the forecast",
        color=MUTED,
        ha="center",
        fontsize=9.5,
    )

    def draw(k):
        t = times[k]
        f = frame_at(t)
        hand = np.array(f["hand"])
        for ax, (key, title, sub, color, end_s) in zip(axes, panels):
            ax.cla()
            ax.set_facecolor(BG)
            ax.set_axis_off()
            ax.set_xlim(-0.2, 0.9)
            ax.set_ylim(-0.75, 0.6)
            ax.set_zlim(FLOOR, 0.92)
            ax.set_box_aspect((1.1, 1.35, 1.64), zoom=1.3)
            ax.view_init(elev=16, azim=-62 + 10 * np.sin(2 * np.pi * k / len(times)))

            # ground grid, below everything the arm reaches
            for g in np.linspace(-0.2, 0.9, 6):
                ax.plot([g, g], [-0.75, 0.6], [FLOOR, FLOOR], color=GRID, lw=0.6)
            for g in np.linspace(-0.75, 0.6, 7):
                ax.plot([-0.2, 0.9], [g, g], [FLOOR, FLOOR], color=GRID, lw=0.6)
            ax.plot([0, 0], [0, 0], [FLOOR, 0], color=MUTED, lw=5, alpha=0.6)

            # hand: present position, forecast path, uncertainty halo
            fx, fy, fz = frames[0]["hand"]
            ax.plot([fx, fx], [fy, fy], [fz, fz + 0.8], color=HAND, lw=1, ls=(0, (2, 3)), alpha=0.6)
            ax.plot_surface(*sphere(hand, 0.06), color=HAND, alpha=0.85, linewidth=0, shade=True)
            ax.plot_surface(*sphere(hand, 0.11), color=HAND, alpha=0.12, linewidth=0)
            ax.plot([hand[0]], [hand[1]], [FLOOR], "o", color=HAND, alpha=0.35, ms=6)

            # end-effector trail
            trail = np.array([frame_at(s)[key][-1] for s in np.arange(0.0, t + 1e-9, 0.04)])
            if len(trail) > 1:
                ax.plot(trail[:, 0], trail[:, 1], trail[:, 2], color=color, lw=1.6, alpha=0.7)

            # arm
            p = np.array(f[key])
            ax.plot(p[:, 0], p[:, 1], FLOOR + 0 * p[:, 2], color="#000000", lw=7, alpha=0.35)
            ax.plot(p[:, 0], p[:, 1], p[:, 2], color=color, lw=7, solid_capstyle="round")
            ax.plot(p[:, 0], p[:, 1], p[:, 2], color=FG, lw=1.2, alpha=0.6)
            ax.scatter(p[1:-1, 0], p[1:-1, 1], p[1:-1, 2], color=FG, s=16, depthshade=False)
            ax.scatter([0], [0], [0], color=MUTED, s=120, marker="s", depthshade=False)

            if t >= end_s:
                status, sc = f"arrived  {end_s:.2f} s", color
            elif key == "direct" and t > 0.1 and frame_at(t)[key] == frame_at(t - 0.06)[key]:
                status, sc = "waiting…", HAND
            else:
                status, sc = "moving", FG
            ax.text2D(0.5, 0.03, status, transform=ax.transAxes, color=sc, ha="center", fontsize=13, weight="bold")

        # timeline
        bar_ax.cla()
        bar_ax.set_facecolor(BG)
        bar_ax.set_xlim(0, sim_end)
        bar_ax.set_ylim(0, 2)
        bar_ax.set_axis_off()
        for row, (_, label, _, color, end_s) in enumerate(reversed(panels)):
            bar_ax.barh(row + 0.5, sim_end, height=0.55, color=GRID)
            bar_ax.barh(row + 0.5, min(t, end_s), height=0.55, color=color)
            bar_ax.text(sim_end * 0.995, row + 0.5, f"{end_s:.2f} s", color=FG, va="center", ha="right", fontsize=8.5)
        bar_ax.axvline(2.0, color=HAND, lw=1, ls=(0, (2, 2)))
        bar_ax.axvline(t, color=FG, lw=1.2)
        bar_ax.text(t, 2.0, f"t = {t:.2f} s", color=FG, ha="center", va="bottom", fontsize=8.5)
        return []

    anim = FuncAnimation(fig, draw, frames=len(times), blit=False)
    anim.save(dst, writer=PillowWriter(fps=FPS), savefig_kwargs={"facecolor": BG})


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
