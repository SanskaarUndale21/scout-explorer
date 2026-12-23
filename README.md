# Scout

**A rover that explores and maps an unknown building by itself, then drives home. ROS 2, simulated in Gazebo, and scored against the building's true floor plan.**

[![CI](https://github.com/SanskaarUndale21/scout-explorer/actions/workflows/ci.yml/badge.svg)](https://github.com/SanskaarUndale21/scout-explorer/actions/workflows/ci.yml)

![exploration](docs/images/exploration.gif)

*White is known floor, grey is unknown. Orange marks the frontiers, where the known world ends. Nobody is steering.*

## Results

Three runs with different random seeds. All three visited every room and returned.

| | Run 1 | Run 2 | Run 3 |
|---|---|---|---|
| Floor mapped | 92.9% | 94.0% | 94.3% |
| Average error of mapped walls | 4.4 cm | 4.2 cm | 3.0 cm |
| Average position error | 5.8 cm | 3.6 cm | 1.3 cm |
| Wheel odometry error at the end, without the laser | 3.6 m | 2.4 m | 1.8 m |
| Distance driven | 90 m | 98 m | 78 m |
| Time | 279 s | 295 s | 225 s |
| Final distance from the start | 0.19 m | 0.19 m | 0.17 m |

One map square is 5 cm. The unmapped remainder is mostly squares along walls and behind furniture.

![result](docs/images/result.png)

## How it works

1. A simulated laser scanner measures distances all around.
2. `slam_toolbox` turns scans and wheel odometry into a map and a position.
3. **This project's explorer** finds frontiers, checks which can be reached safely, and picks one.
4. Nav2 drives there. If the laser has already revealed that area on the way, the explorer picks again.
5. When no reachable frontier is left, the robot goes home.

The exploration algorithm, robot model, building and scoring are written for this project. Mapping, path following and simulation use standard packages, configured in `config/`.

| File | What it holds |
|---|---|
| `scout/frontier.py` | The exploration algorithm, free of ROS code |
| `scout/explorer_node.py` | Connects it to the map and to Nav2 |
| `scout/world.py` | The building, used for both simulation and scoring |
| `scout/recorder_node.py`, `tools/make_report.py` | Recording, scoring, figures |
| `urdf/scout.urdf.xacro` | The robot |

## It did not work the first time

The first complete run announced success with 73% of the floor mapped. The mapper had confused two similar pieces of corridor and drawn a wall across a doorway. [What went wrong, and how it was found](docs/lessons.md) is the most useful page here.

## Run it

Needs Ubuntu 22.04 with ROS 2 Humble. It runs without a display, and three runs side by side worked on a laptop-class processor with two cores.

```bash
sudo apt install ros-humble-desktop ros-humble-gazebo-ros-pkgs ros-humble-navigation2 \
    ros-humble-nav2-bringup ros-humble-slam-toolbox ros-humble-xacro python3-colcon-common-extensions

tools/run.sh results/my_run.npz 900 1          # output, time limit, random seed
python3 tools/make_report.py results/my_run.npz
```

To watch in Gazebo, build the package in a workspace and use `ros2 launch scout explore.launch.py gui:=true`.

The algorithm has its own tests, which need only NumPy. One of them explores the whole building in about 3 seconds:

```bash
pytest test
```

## Limits

- Simulation only. It has not run on a real robot.
- The building is flat, and nothing in it moves.
- Three runs in one building show that it works here, not everywhere.

## Learn

**[Mobile robotics, from zero](learn/README.md)**: nine short lessons, from wheels and lasers to mapping and exploration.

## License

MIT
