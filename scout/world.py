"""
The building to explore, described once and used three ways: as a Gazebo world, as the
true floor plan for scoring the robot's map, and for drawing.

Coordinates are metres. The robot starts at START and its map has its origin there.
"""
import sys

import numpy as np

SIZE = (12.0, 9.0)
WALL = 0.15
HEIGHT = 0.6
START = (1.0, 4.5)

# wall centre lines (x0, y0, x1, y1); gaps between pieces are doorways, 1 m wide
WALLS = [
    (0, 0, 12, 0), (12, 0, 12, 9), (12, 9, 0, 9), (0, 9, 0, 0),
    (0, 3.8, 1.5, 3.8), (2.5, 3.8, 5.5, 3.8), (6.5, 3.8, 9.5, 3.8), (10.5, 3.8, 12, 3.8),      # corridor, south side
    (0, 5.2, 2.0, 5.2), (3.0, 5.2, 8.0, 5.2), (9.0, 5.2, 12, 5.2),                              # corridor, north side
    (4, 0, 4, 3.8), (8, 0, 8, 1.4), (8, 2.4, 8, 3.8), (5, 5.2, 5, 6.8), (5, 7.8, 5, 9),         # between rooms
]
BOXES = [(2.0, 1.2, 0.8, 0.5), (6.8, 1.0, 0.6, 0.6), (2.0, 7.5, 1.2, 0.5), (8.5, 7.2, 1.4, 0.6), (10.8, 8.2, 0.5, 0.5)]  # x, y, w, d
CYLINDERS = [(10.5, 1.2, 0.3), (7.4, 4.55, 0.18)]                                              # x, y, radius


def rectangles():
    """Every wall and box as an axis-aligned rectangle (x0, y0, x1, y1)."""
    h = WALL / 2
    out = [(min(a, c) - h, min(b, d) - h, max(a, c) + h, max(b, d) + h) for a, b, c, d in WALLS]
    return out + [(x - w / 2, y - d / 2, x + w / 2, y + d / 2) for x, y, w, d in BOXES]


def occupied(x, y):
    """True where a point lies inside a solid object. Works on arrays."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    hit = np.zeros(np.broadcast(x, y).shape, bool)
    for x0, y0, x1, y1 in rectangles():
        hit |= (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
    for cx, cy, r in CYLINDERS:
        hit |= (x - cx) ** 2 + (y - cy) ** 2 <= r * r
    return hit


def sdf():
    def solid(name, x, y, geometry, colour):
        return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {HEIGHT / 2} 0 0 0</pose><link name="l">'
                f'<collision name="c"><geometry>{geometry}</geometry></collision><visual name="v"><geometry>{geometry}</geometry>'
                f'<material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material></visual></link></model>')

    parts = []
    for i, (x0, y0, x1, y1) in enumerate(rectangles()):
        colour = "0.8 0.8 0.75 1" if i < len(WALLS) else "0.7 0.45 0.25 1"
        parts.append(solid(f"box{i}", (x0 + x1) / 2, (y0 + y1) / 2,
                           f"<box><size>{x1 - x0:.3f} {y1 - y0:.3f} {HEIGHT}</size></box>", colour))
    for i, (x, y, r) in enumerate(CYLINDERS):
        parts.append(solid(f"cylinder{i}", x, y, f"<cylinder><radius>{r}</radius><length>{HEIGHT}</length></cylinder>", "0.3 0.5 0.7 1"))
    return ('<?xml version="1.0"?><sdf version="1.6"><world name="building">'
            '<include><uri>model://ground_plane</uri></include><include><uri>model://sun</uri></include>'
            '<physics type="ode"><max_step_size>0.004</max_step_size><real_time_update_rate>250</real_time_update_rate></physics>'
            + "".join(parts) + "</world></sdf>")


def main():
    with open(sys.argv[1], "w") as f:
        f.write(sdf())


if __name__ == "__main__":
    main()
