# Lesson 1: What a mobile robot has to solve

You wake up in a dark building with a torch. You want to draw a floor plan. You need to answer the same questions as this robot:

1. **Where am I?** (localization)
2. **What is around me?** (mapping)
3. **How do I get from here to there?** (planning)
4. **Where should I go next?** (exploration)

![exploration](../docs/images/exploration.gif)

White is known floor, black is wall, grey is unknown. Nobody steers. Orange marks places where the known world ends.

The questions depend on each other. You need a map to know where you are, and you need to know where you are to draw a map.

## Sense, think, act

Every robot repeats a loop: read the sensors, decide, move. The parts run at different speeds:

| Part | How often |
|---|---|
| Wheel control | 30 times per second |
| Following a path | 15 times per second |
| Laser scan | 8 times per second |
| Choosing where to explore | once per second |

## Why simulate?

A simulated robot does not break, and we know the exact truth. We can measure how wrong the robot's map is, which is difficult in a real building.

Next: [Wheels and odometry](02-wheels-and-odometry.md)
