import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from scout.frontier import choose, clusters, distances, find_frontiers, frontier_mask, grow  # noqa: E402
from scout.world import START, SIZE, occupied  # noqa: E402


def room(rows=20, cols=30):
    g = np.zeros((rows, cols), int)
    g[0] = g[-1] = 100
    g[:, 0] = g[:, -1] = 100
    return g


def test_fully_known_room_has_no_frontier():
    assert find_frontiers(room(), (10, 10), 1) == []


def test_frontier_is_the_edge_of_the_unknown():
    g = room()
    g[:, 20:] = -1
    m = frontier_mask(g)
    assert m[1:-1, 19].all() and m.sum() == 18
    f, = find_frontiers(g, (10, 5), 1)
    assert f.size == 18 and abs(f.goal[0] - 10) <= 1 and f.goal[1] == 19


def test_unreachable_frontier_is_ignored():
    g = room()
    g[:, 12] = 100
    g[:, 25:] = -1
    assert find_frontiers(g, (10, 5), 1) == []


def test_robot_does_not_fit_through_a_narrow_gap():
    g = room()
    g[:, 12] = 100
    g[9:12, 12] = 0                  # gap of 3 cells
    g[:, 25:] = -1
    assert len(find_frontiers(g, (10, 5), 1)) == 1
    assert find_frontiers(g, (10, 5), 3) == []


def test_goals_keep_their_distance_from_walls():
    g = room()
    g[:, 20:] = -1
    clear = ~grow(g >= 50, 4)
    for f in find_frontiers(g, (10, 5), 4):
        assert clear[f.goal]


def test_failed_goals_are_avoided():
    g = room()
    g[:, 20:] = -1
    first = find_frontiers(g, (10, 5), 1)[0].goal
    again = find_frontiers(g, (10, 5), 1, avoid=[first], avoid_radius=5)
    assert all((f.goal[0] - first[0]) ** 2 + (f.goal[1] - first[1]) ** 2 > 25 for f in again)


def test_distance_goes_around_walls():
    safe = np.ones((11, 11), bool)
    safe[0:10, 5] = False
    d = distances(safe, (0, 0))
    assert d[0, 10] > 20 and np.isinf(distances(np.eye(3, dtype=bool) & False, (0, 0))[2, 2])


def test_near_beats_far_and_long_beats_short():
    g = room(40, 60)
    g[1:12, 40:] = -1
    g[30:39, 1:4] = -1
    fs = find_frontiers(g, (33, 10), 1)
    assert len(fs) == 2 and choose(fs).goal[1] < 10
    assert choose([]) is None


def test_clusters_split_and_join():
    m = np.zeros((6, 6), bool)
    m[0, 0] = m[1, 1] = m[5, 5] = True
    assert sorted(len(c) for c in clusters(m)) == [1, 2]


def test_exploring_the_real_floor_plan_sees_everything():
    """Whole algorithm on the true building with a simple 3 m sensor and no motion errors."""
    res = 0.1
    x = np.arange(res / 2, SIZE[0], res)
    y = np.arange(res / 2, SIZE[1], res)
    truth = np.where(occupied(*np.meshgrid(x, y)), 100, 0)
    grid = np.full_like(truth, -1)
    robot = (int(START[1] / res), int(START[0] / res))
    for step in range(200):
        for a in np.linspace(0, 2 * np.pi, 720, endpoint=False):
            for k in np.arange(0, 3.0 / res, 0.5):
                r, c = int(round(robot[0] + k * np.sin(a))), int(round(robot[1] + k * np.cos(a)))
                if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]):
                    break
                grid[r, c] = truth[r, c]
                if truth[r, c]:
                    break
        f = choose(find_frontiers(grid, robot, 2.2, min_size=4))
        if f is None:
            break
        robot = f.goal
    free = truth == 0
    seen = (grid == 0) & free
    assert step < 60, "too many stops"
    assert seen.sum() > 0.97 * free.sum()
