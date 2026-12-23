"""
Frontier exploration, from scratch (B. Yamauchi, 1997).

A frontier is where known free space touches the unknown. Driving to a frontier
always reveals something new, and when no reachable frontier is left, everything
that can be reached has been seen.

This file has no ROS in it: it takes a grid and returns a decision, so it can be
tested on its own. Grid values follow ROS: -1 unknown, 0 free ... 100 occupied.
Cells are (row, column).
"""
from collections import deque
from dataclasses import dataclass
from heapq import heappop, heappush

import numpy as np

UNKNOWN = -1
OCCUPIED = 50                       # at or above this value a cell counts as an obstacle
N4 = ((1, 0), (-1, 0), (0, 1), (0, -1))
N8 = N4 + ((1, 1), (1, -1), (-1, 1), (-1, -1))


@dataclass
class Frontier:
    size: int                       # number of cells
    goal: tuple                     # safe cell to drive to
    distance: float                 # length of the way there, in cells
    centre: tuple                   # middle of the frontier


def grow(mask, radius):
    """Every cell within `radius` cells of a True cell."""
    r = int(np.ceil(radius))
    out = mask.copy()
    rows, cols = mask.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if (dr or dc) and dr * dr + dc * dc <= radius * radius:
                a = mask[max(0, -dr):rows - max(0, dr), max(0, -dc):cols - max(0, dc)]
                out[max(0, dr):rows - max(0, -dr), max(0, dc):cols - max(0, -dc)] |= a
    return out


def frontier_mask(grid):
    """Free cells with at least one unknown neighbour (up, down, left, right)."""
    unknown = grid == UNKNOWN
    near = np.zeros_like(unknown)
    near[1:] |= unknown[:-1]
    near[:-1] |= unknown[1:]
    near[:, 1:] |= unknown[:, :-1]
    near[:, :-1] |= unknown[:, 1:]
    return near & (grid >= 0) & (grid < OCCUPIED)


def clusters(mask):
    """Group touching cells (diagonals count)."""
    todo = mask.copy()
    out = []
    for start in zip(*np.nonzero(mask)):
        if not todo[start]:
            continue
        todo[start] = False
        queue, group = deque([start]), []
        while queue:
            r, c = queue.popleft()
            group.append((int(r), int(c)))
            for dr, dc in N8:
                q = (r + dr, c + dc)
                if 0 <= q[0] < mask.shape[0] and 0 <= q[1] < mask.shape[1] and todo[q]:
                    todo[q] = False
                    queue.append(q)
        out.append(group)
    return out


def distances(safe, start):
    """Shortest way from start to every safe cell (Dijkstra; diagonal steps cost sqrt 2)."""
    dist = np.full(safe.shape, np.inf)
    dist[start] = 0.0
    heap = [(0.0, start)]
    rows, cols = safe.shape
    while heap:
        d, (r, c) = heappop(heap)
        if d > dist[r, c]:
            continue
        for dr, dc in N8:
            q = (r + dr, c + dc)
            if 0 <= q[0] < rows and 0 <= q[1] < cols and safe[q]:
                e = d + (1.0 if not (dr and dc) else 2 ** 0.5)
                if e < dist[q]:
                    dist[q] = e
                    heappush(heap, (e, q))
    return dist


def nearest(mask, cell, limit):
    """Closest True cell to `cell`, or None if there is none within `limit` cells."""
    r, c = np.nonzero(mask)
    if len(r) == 0:
        return None
    d2 = (r - cell[0]) ** 2 + (c - cell[1]) ** 2
    k = int(np.argmin(d2))
    return (int(r[k]), int(c[k])) if d2[k] <= limit * limit else None


def find_frontiers(grid, robot, clearance, min_size=8, avoid=(), avoid_radius=0.0, reach=12):
    """
    All frontiers worth visiting, with a safe goal for each.

    clearance     cells to keep between the robot's centre and any obstacle
    avoid         goals that failed before; goals within avoid_radius of them are skipped
    reach         how far from a frontier its goal may lie, in cells
    """
    grid = np.asarray(grid)
    safe = (grid >= 0) & (grid < OCCUPIED) & ~grow(grid >= OCCUPIED, clearance)
    start = nearest(safe, robot, 3 * clearance + 3)
    if start is None:
        return []
    dist = distances(safe, start)
    reachable = np.isfinite(dist)
    out = []
    for group in clusters(frontier_mask(grid)):
        if len(group) < min_size:
            continue
        cells = np.array(group)
        mean = cells.mean(axis=0)
        centre = tuple(int(v) for v in cells[np.argmin(((cells - mean) ** 2).sum(axis=1))])
        allowed = reachable.copy()
        for a in avoid:
            r, c = np.ogrid[:grid.shape[0], :grid.shape[1]]
            allowed &= (r - a[0]) ** 2 + (c - a[1]) ** 2 > avoid_radius ** 2
        goal = nearest(allowed, centre, reach)
        if goal is not None:
            out.append(Frontier(len(group), goal, float(dist[goal]), centre))
    return out


def choose(frontiers, size_weight=0.6):
    """Prefer near frontiers, and among those the long ones, which reveal more."""
    return min(frontiers, key=lambda f: f.distance - size_weight * f.size, default=None)
