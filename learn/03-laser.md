# Lesson 3: Seeing with a laser

A **lidar** sends out a beam of light and measures the distance to whatever it hits. Spin it, and you get distances all around.

Scout's lidar measures 360 directions, 8 times per second, up to 6 metres, with an error of about 1 cm.

## From distances to points

A measurement is a pair: angle and distance. To place it on a map:

```
x = robot_x + distance * cos(robot_angle + beam_angle)
y = robot_y + distance * sin(robot_angle + beam_angle)
```

The robot's own position and angle are in the formula. If they are wrong, the wall is drawn in the wrong place.

## What a beam tells you

A beam that travels 4 metres and hits a wall says two things:

- there is something **at** 4 metres
- there is nothing **before** 4 metres

The second is just as useful. It is how a robot learns where it can drive.

## What it cannot tell you

The lidar sees one flat slice, at its own height. It would miss a table top or a step. It cannot see around corners, which is why the robot has to move.

Next: [Maps made of squares](04-grid-maps.md)
