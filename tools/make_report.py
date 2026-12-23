#!/usr/bin/env python3
"""
Score a recorded run against the true floor plan and draw the figures.

usage: make_report.py results/run.npz
"""
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Circle, Rectangle

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
sys.path.insert(0, ROOT)
from scout.frontier import frontier_mask  # noqa: E402
from scout.world import CYLINDERS, SIZE, START, occupied, rectangles  # noqa: E402

IMG = os.path.join(ROOT, "docs", "images")
d = np.load(sys.argv[1])
P, res = d["path"], float(d["resolution"])
t = P[:, 0]
truth = P[:, 1:4]
slam = P[:, 4:7] + [*START, 0]          # map frame starts at the robot's starting place
odom = P[:, 7:10] + [*START, 0]
maps = [(float(d["map_times"][i]), d[f"map{i}"], d["map_origins"][i] + START) for i in range(len(d["map_times"]))]


def cell_centres(m, origin):
    return (origin[0] + (np.arange(m.shape[1]) + 0.5) * res, origin[1] + (np.arange(m.shape[0]) + 0.5) * res)


# ------------------------------------------------------------------ scores
xs, ys = np.arange(res / 2, SIZE[0], res), np.arange(res / 2, SIZE[1], res)
X, Y = np.meshgrid(xs, ys)
free = ~occupied(X, Y)


def coverage(m, origin):
    c = np.floor((X - origin[0]) / res).astype(int)
    r = np.floor((Y - origin[1]) / res).astype(int)
    ok = (r >= 0) & (r < m.shape[0]) & (c >= 0) & (c < m.shape[1])
    seen = np.zeros_like(free)
    seen[ok] = m[r[ok], c[ok]] == 0
    return (seen & free).sum() / free.sum()


cov = [coverage(m, o) for _, m, o in maps]
_, final, origin = maps[-1]
cx, cy = cell_centres(final, origin)
gx, gy = np.meshgrid(cx, cy)
wall_x, wall_y = gx[final >= 50], gy[final >= 50]
fine = np.arange(-0.3, 12.3, 0.02)
fx, fy = np.meshgrid(fine, np.arange(-0.3, 9.3, 0.02))
solid = occupied(fx, fy)
edge = solid & ~(np.roll(solid, 1, 0) & np.roll(solid, -1, 0) & np.roll(solid, 1, 1) & np.roll(solid, -1, 1))
ex, ey = fx[edge], fy[edge]
err = np.array([np.sqrt(np.min((ex - a) ** 2 + (ey - b) ** 2)) for a, b in zip(wall_x, wall_y)])
e_slam = np.hypot(*(slam[:, :2] - truth[:, :2]).T)
e_odom = np.hypot(*(odom[:, :2] - truth[:, :2]).T)
status = str(d["status"]).split()
score = dict(
    finished=status[0] == "done", goals=int(status[1]) if len(status) > 1 else None,
    abandoned_goals=int(status[2]) if len(status) > 2 else None, seconds=round(float(t[-1]), 1),
    distance_m=round(float(np.hypot(*np.diff(truth[:, :2], axis=0).T).sum()), 1),
    floor_area_m2=round(float(free.sum() * res * res), 1), coverage_percent=round(100 * cov[-1], 1),
    wall_error_mean_cm=round(100 * float(err.mean()), 1), wall_error_95_percent_cm=round(100 * float(np.percentile(err, 95)), 1),
    position_error_mean_cm=round(100 * float(e_slam.mean()), 1), position_error_max_cm=round(100 * float(e_slam.max()), 1),
    odometry_error_final_cm=round(100 * float(e_odom[-1]), 1),
    final_distance_from_start_m=round(float(np.hypot(truth[-1, 0] - truth[0, 0], truth[-1, 1] - truth[0, 1])), 2))
json.dump(score, open(os.path.splitext(sys.argv[1])[0] + "_score.json", "w"), indent=1)
print(json.dumps(score, indent=1))
if "--score-only" in sys.argv:
    sys.exit()

# ------------------------------------------------------------------ figures
SHADE = {"unknown": 0.72, "free": 1.0, "wall": 0.0}


def picture(m):
    return np.where(m < 0, SHADE["unknown"], np.where(m >= 50, SHADE["wall"], SHADE["free"]))


def show(ax, m, o):
    ax.set_facecolor(str(SHADE["unknown"]))
    ax.imshow(picture(m), cmap="gray", vmin=0, vmax=1, origin="lower", interpolation="nearest",
              extent=(o[0], o[0] + m.shape[1] * res, o[1], o[1] + m.shape[0] * res))
    ax.set_xlim(-0.4, SIZE[0] + 0.4)
    ax.set_ylim(-0.4, SIZE[1] + 0.4)
    ax.set_aspect("equal")


def plan(ax, **kw):
    for x0, y0, x1, y1 in rectangles():
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, **kw))
    for x, y, r in CYLINDERS:
        ax.add_patch(Circle((x, y), r, **kw))


fig, ax = plt.subplots(1, 2, figsize=(14, 5.6))
plan(ax[0], fc="#7a7a72", ec="none")
ax[0].set_xlim(-0.4, 12.4)
ax[0].set_ylim(-0.4, 9.4)
ax[0].set_aspect("equal")
ax[0].plot(*START, "o", ms=9, color="#55A868")
ax[0].text(START[0] + 0.25, START[1] + 0.15, "start", color="#2a6f2a", fontweight="bold")
ax[0].set_title("The real building", loc="left", fontweight="bold")
show(ax[1], final, origin)
plan(ax[1], fc="none", ec="#C44E52", lw=0.7)
ax[1].plot(truth[:, 0], truth[:, 1], color="#4C72B0", lw=1.3)
ax[1].plot(*START, "o", ms=9, color="#55A868")
ax[1].set_title(f"The robot's map after {t[-1]:.0f} s (blue: its path, red: true walls)", loc="left", fontweight="bold")
for a in ax:
    a.set_xlabel("metres")
fig.tight_layout()
fig.savefig(os.path.join(IMG, "result.png"), dpi=140, bbox_inches="tight")
plt.close(fig)

fig, ax = plt.subplots(1, 2, figsize=(13, 4.4))
ax[0].plot([m[0] for m in maps], [100 * c for c in cov], "o-", ms=4, color="#4C72B0")
ax[0].set_ylim(0, 102)
ax[0].set_ylabel("floor area mapped (%)")
ax[0].set_title("Coverage", loc="left", fontweight="bold")
ax[1].plot(t, 100 * e_odom, color="#DD8452", label="wheel odometry alone")
ax[1].plot(t, 100 * e_slam, color="#4C72B0", label="with laser mapping (SLAM)")
ax[1].set_ylabel("position error (cm)")
ax[1].set_title("Knowing where it is", loc="left", fontweight="bold")
ax[1].legend()
for a in ax:
    a.set_xlabel("time (s)")
    a.grid(alpha=0.3)
    a.spines[["top", "right"]].set_visible(False)
fig.tight_layout()
fig.savefig(os.path.join(IMG, "scores.png"), dpi=140)
plt.close(fig)

pick = [int(round(v)) for v in np.linspace(0, len(maps) - 1, 6)]
fig, axes = plt.subplots(2, 3, figsize=(14, 7.4))
for a, i in zip(axes.flat, pick):
    tm, m, o = maps[i]
    show(a, m, o)
    k = t <= tm + 0.5
    a.plot(truth[k, 0], truth[k, 1], color="#4C72B0", lw=1.3)
    r, c = np.nonzero(frontier_mask(m))
    a.plot(o[0] + (c + 0.5) * res, o[1] + (r + 0.5) * res, ".", ms=2.5, color="#DD8452")
    a.set_title(f"{max(tm, 0):.0f} s: {100 * cov[i]:.0f}% mapped", loc="left", fontweight="bold")
    a.set_xticks([])
    a.set_yticks([])
fig.suptitle("Orange marks the frontiers: the edges between known and unknown", y=0.995)
fig.tight_layout()
fig.savefig(os.path.join(IMG, "exploration_steps.png"), dpi=130)
plt.close(fig)

fig, ax = plt.subplots(figsize=(7.2, 5.6))


def frame(i):
    ax.clear()
    tm, m, o = maps[i]
    show(ax, m, o)
    k = t <= tm + 0.5
    ax.plot(truth[k, 0], truth[k, 1], color="#4C72B0", lw=1.3)
    r, c = np.nonzero(frontier_mask(m))
    ax.plot(o[0] + (c + 0.5) * res, o[1] + (r + 0.5) * res, ".", ms=2.5, color="#DD8452")
    if k.any():
        x, y, yaw = truth[k][-1]
        ax.add_patch(Circle((x, y), 0.2, fc="#C44E52", ec="black", zorder=5))
        ax.plot([x, x + 0.35 * np.cos(yaw)], [y, y + 0.35 * np.sin(yaw)], color="black", lw=2, zorder=6)
    ax.set_title(f"{max(tm, 0):3.0f} s   {100 * cov[i]:.0f}% mapped", loc="left", fontweight="bold")
    ax.set_xticks([])
    ax.set_yticks([])


fig.tight_layout()
FuncAnimation(fig, frame, frames=list(range(len(maps))) + [len(maps) - 1] * 6).save(
    os.path.join(IMG, "exploration.gif"), writer=PillowWriter(fps=4), dpi=75)
print("figures written to docs/images")
