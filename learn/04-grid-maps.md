# Lesson 4: Maps made of squares

The map is a grid. Each square is 5 cm wide and holds one number:

| Value | Meaning |
|---|---|
| -1 | unknown |
| 0 | free |
| 100 | occupied |

This is an **occupancy grid**. The building here needs about 240 x 180 squares.

## Many opinions

A single beam can be wrong. So each square collects votes: beams that passed through say free, beams that ended there say occupied. After enough votes, the square is decided.

## Making room for the robot

The robot is a disc with a radius of 20 cm, but it is easier to plan for a point. The trick is to make every wall 20 cm thicker and shrink the robot to a point. This is called **inflation**. Anywhere the point can go in the inflated map, the real robot fits.

**See it in the code:** `grow()` in `scout/frontier.py` inflates obstacles.

Next: [SLAM](05-slam.md)
