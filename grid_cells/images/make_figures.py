"""Draw diagram.png and animation.gif for the grid-cells question.

Usage: python make_figures.py   (needs matplotlib, numpy, pillow)
Writes the images next to this script.
"""
import math
import os
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FuncAnimation, PillowWriter  # noqa: E402
from matplotlib.patches import FancyArrowPatch, Rectangle  # noqa: E402

OUT = os.path.dirname(os.path.abspath(__file__))
RES = 1.0
MIN_SUPPORT = 2
COLORS = ["#2a78d6", "#e0782b", "#8a4fc9"]
GREEN = "#1f9d55"
XLIM, YLIM = (-2.0, 6.0), (-1.0, 5.0)

# Each frame: name, yaw (rad), translation, and the WORLD points we want it to see.
# The local points are computed from these, so the example lands where we want.
SPEC = [
    ("A", 0.0, (1.0, 1.0), [(1.3, 1.4), (1.7, 1.75), (3.5, 1.5), (4.6, 3.6)]),
    ("B", math.pi / 2, (4.0, 0.0), [(1.5, 1.6), (3.4, 1.3), (2.5, 3.5)]),
    ("C", -math.pi / 4, (0.0, 3.0), [(1.3, 1.2), (2.6, 3.3), (-0.6, 2.4)]),
]


def rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


def cell_of(p):
    return (math.floor(p[0] / RES), math.floor(p[1] / RES))


frames = []
for name, yaw, t, world in SPEC:
    t = np.array(t)
    world = np.array(world)
    local = (rot(yaw).T @ (world - t).T).T  # inverse transform
    frames.append(dict(name=name, yaw=yaw, t=t, local=local, world=world))

# Votes exactly as the solution computes them.
votes = defaultdict(int)
for f in frames:
    for c in {cell_of(p) for p in f["world"]}:
        votes[c] += 1


def setup_world(ax, title=None):
    ax.set_xlim(*XLIM)
    ax.set_ylim(*YLIM)
    ax.set_aspect("equal")
    ax.set_xticks(np.arange(XLIM[0], XLIM[1] + 1, RES))
    ax.set_yticks(np.arange(YLIM[0], YLIM[1] + 1, RES))
    ax.grid(True, color="#cfcfcf", lw=0.8)
    ax.tick_params(labelsize=8)
    ax.axhline(0, color="#888", lw=1)
    ax.axvline(0, color="#888", lw=1)
    ax.set_xlabel("world x", fontsize=9)
    ax.set_ylabel("world y", fontsize=9)
    if title:
        ax.set_title(title, fontsize=11)


def draw_axes(ax, yaw, t, color, length=0.8, alpha=1.0, label=None):
    """Draw a frame's local x/y axes at pose (yaw, t)."""
    R = rot(yaw)
    for vec, ls in ((R[:, 0], "-"), (R[:, 1], "--")):
        ax.add_patch(FancyArrowPatch(t, t + length * vec, arrowstyle="-|>", mutation_scale=10,
                                     color=color, lw=1.6, ls=ls, alpha=alpha))
    if label:
        ax.annotate(label, t, xytext=(-14, -12), textcoords="offset points", color=color,
                    fontsize=9, fontweight="bold", alpha=alpha)


def shade_cell(ax, c, color, alpha, lw=0, edge=None):
    return ax.add_patch(Rectangle((c[0] * RES, c[1] * RES), RES, RES, facecolor=color,
                                  alpha=alpha, lw=lw, edgecolor=edge))


def draw_votes(ax, counts, final=False):
    for c, n in counts.items():
        ok = n >= MIN_SUPPORT
        if final and ok:
            ax.add_patch(Rectangle((c[0] * RES, c[1] * RES), RES, RES, facecolor=GREEN,
                                   alpha=0.22, edgecolor=GREEN, lw=2.5))
        else:
            shade_cell(ax, c, "#999999", 0.12)
        # Vote badge in the cell's top-left corner, clear of the points.
        ax.text((c[0] + 0.14) * RES, (c[1] + 0.84) * RES, str(n), ha="center", va="center",
                fontsize=10, fontweight="bold", color="white", zorder=6,
                bbox=dict(boxstyle="circle,pad=0.25", fc=GREEN if (final and ok) else "#777", ec="none"))


# --------------------------------------------------------------------------- diagram.png
def make_diagram():
    fig = plt.figure(figsize=(14, 9))
    gs = fig.add_gridspec(3, 2, width_ratios=[1, 2.6], hspace=0.45, wspace=0.12)

    for i, f in enumerate(frames):
        ax = fig.add_subplot(gs[i, 0])
        col = COLORS[i]
        pts = f["local"]
        ax.set_xlim(min(-0.6, pts[:, 0].min() - 0.5), max(3.0, pts[:, 0].max() + 1.4))
        ax.set_ylim(min(-0.6, pts[:, 1].min() - 0.5), max(1.2, pts[:, 1].max() + 0.6))
        ax.set_aspect("equal")
        ax.grid(True, color="#eee")
        ax.tick_params(labelsize=7)
        draw_axes(ax, 0.0, np.zeros(2), col, length=0.9)
        ax.scatter(pts[:, 0], pts[:, 1], s=40, color=col, zorder=3)
        for j, p in enumerate(pts):
            ax.annotate(f"({p[0]:.2f}, {p[1]:.2f})", p, xytext=(5, 4), textcoords="offset points",
                        fontsize=7, color="#333")
        ax.set_title(f"Frame {f['name']} — local coordinates\n"
                     f"yaw = {math.degrees(f['yaw']):+.0f}°,  (tx, ty) = ({f['t'][0]:g}, {f['t'][1]:g})",
                     fontsize=9.5, color=col)

    ax = fig.add_subplot(gs[:, 1])
    setup_world(ax)
    draw_votes(ax, votes, final=True)
    for i, f in enumerate(frames):
        col = COLORS[i]
        draw_axes(ax, f["yaw"], f["t"], col, label=f["name"])
        w = f["world"]
        ax.scatter(w[:, 0], w[:, 1], s=55, color=col, edgecolor="white", lw=0.8, zorder=4,
                   label=f"Frame {f['name']} points")

    # Call-outs for the two classic traps.
    ax.annotate("Frame A has 2 points in cell (1, 1)\n→ still only ONE vote from A",
                (1.3, 1.4), xytext=(-1.9, -0.4), fontsize=9,
                arrowprops=dict(arrowstyle="->", color=COLORS[0]), color="#333")
    ax.annotate("", (1.7, 1.75), xytext=(-0.3, -0.05),
                arrowprops=dict(arrowstyle="->", color=COLORS[0]))
    ax.annotate("x = -0.6 → floor = -1 (not 0)\ncell (-1, 2): only 1 vote",
                (-0.6, 2.4), xytext=(-1.9, 4.25), fontsize=9,
                arrowprops=dict(arrowstyle="->", color="#333"), color="#333")
    ax.plot([], [], color="#555", lw=1.6, label="frame pose: local x-axis")
    ax.plot([], [], color="#555", lw=1.6, ls="--", label="frame pose: local y-axis")
    ax.legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=8.5, framealpha=0.95)
    qualifying = sorted(c for c, n in votes.items() if n >= MIN_SUPPORT)
    ax.set_title(f"World coordinates — number = distinct frames that hit the cell.   "
                 f"resolution = {RES:g}, min_support = {MIN_SUPPORT}\n"
                 f"Answer (green): {', '.join(str(c) for c in qualifying)}", fontsize=10.5)

    fig.suptitle("Grid Cells Observed by Multiple Frames:  rotate by yaw (CCW) → translate by (tx, ty) "
                 "→ floor(x / res), floor(y / res) → count distinct frames per cell",
                 fontsize=11.5, fontweight="bold", y=0.985)
    fig.savefig(os.path.join(OUT, "diagram.png"), dpi=110, bbox_inches="tight")
    plt.close(fig)


# --------------------------------------------------------------------------- animation.gif
def ease(u):
    return 0.5 - 0.5 * math.cos(math.pi * min(max(u, 0.0), 1.0))


N_SHOW, N_ROT, N_TRANS, N_VOTE, N_END = 10, 16, 16, 12, 30
STEPS = []  # (frame index, phase, u)
for i in range(len(frames)):
    for phase, n in (("show", N_SHOW), ("rotate", N_ROT), ("translate", N_TRANS), ("vote", N_VOTE)):
        for k in range(n):
            STEPS.append((i, phase, (k + 1) / n))
STEPS += [(len(frames), "final", (k + 1) / N_END) for k in range(N_END)]


def make_gif():
    fig, ax = plt.subplots(figsize=(7.6, 6.2))

    def draw(step):
        ax.clear()
        setup_world(ax)
        i, phase, u = STEPS[step]

        # Votes from frames already processed.
        done = defaultdict(int)
        for f in frames[:i]:
            for c in {cell_of(p) for p in f["world"]}:
                done[c] += 1
        draw_votes(ax, done, final=(phase == "final"))
        for j, f in enumerate(frames[:i]):
            ax.scatter(f["world"][:, 0], f["world"][:, 1], s=30, color=COLORS[j], alpha=0.45, zorder=3)

        if phase == "final":
            q = sorted(c for c, n in votes.items() if n >= MIN_SUPPORT)
            ax.set_title(f"Keep cells with ≥ {MIN_SUPPORT} distinct frames\n"
                         f"Answer: {', '.join(str(c) for c in q)}", fontsize=11, color=GREEN)
            return

        f = frames[i]
        col = COLORS[i]
        yaw, t = f["yaw"], f["t"]
        if phase == "show":
            cur_yaw, cur_t, alpha = 0.0, np.zeros(2), ease(u)
            msg = "1. points in the frame's LOCAL coordinates"
        elif phase == "rotate":
            cur_yaw, cur_t, alpha = yaw * ease(u), np.zeros(2), 1.0
            msg = f"2. rotate counterclockwise by yaw = {math.degrees(yaw):+.0f}°"
        elif phase == "translate":
            cur_yaw, cur_t, alpha = yaw, t * ease(u), 1.0
            msg = f"3. translate by (tx, ty) = ({t[0]:g}, {t[1]:g})"
        else:
            cur_yaw, cur_t, alpha = yaw, t, 1.0
            msg = "4. floor → cells; each cell gets ONE vote from this frame"

        pts = (rot(cur_yaw) @ f["local"].T).T + cur_t
        draw_axes(ax, cur_yaw, cur_t, col, alpha=alpha, label=f["name"])
        if phase == "vote":
            for c in {cell_of(p) for p in f["world"]}:
                ax.add_patch(Rectangle((c[0] * RES, c[1] * RES), RES, RES, facecolor=col,
                                       alpha=0.35 * ease(u), edgecolor=col, lw=2))
                ax.text((c[0] + 0.5) * RES, (c[1] + 0.82) * RES, "+1", ha="center", va="center",
                        fontsize=10, fontweight="bold", color=col, alpha=ease(u))
        ax.scatter(pts[:, 0], pts[:, 1], s=55, color=col, edgecolor="white", lw=0.8, alpha=alpha, zorder=4)
        ax.set_title(f"Frame {f['name']}  ({i + 1}/{len(frames)})   {msg}", fontsize=10.5, color=col)

    anim = FuncAnimation(fig, draw, frames=len(STEPS))
    fig.tight_layout()
    anim.save(os.path.join(OUT, "animation.gif"), writer=PillowWriter(fps=12), dpi=80)
    plt.close(fig)


if __name__ == "__main__":
    print("votes:", dict(sorted(votes.items())))
    make_diagram()
    make_gif()
    print("written to", OUT)
