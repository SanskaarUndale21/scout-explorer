# Lesson 5: SLAM: mapping and locating together

SLAM means Simultaneous Localization And Mapping.

## Matching scans

Take the newest laser scan. Odometry gives a rough idea of where the robot is. Slide and turn the scan a little until its walls line up with walls already on the map. The best fit gives a much better position. Draw the scan there, then repeat.

This keeps the error to a few centimetres, but not to zero. Over a long journey it still grows.

## Loop closure

When the robot returns to a place it has seen before, it can compare. If the map says it is 30 cm from where it ought to be, that error is spread back along the whole route, and everything snaps into place.

## The danger

Loop closure is powerful, and dangerous when wrong. In an early run of this project, the robot had tracked its position to within 6 cm. Then the mapper decided that one piece of corridor was another. It "corrected" the map by a full metre and drew a wall across a doorway. The robot concluded that there was nothing left to explore.

Offices, corridors and hotels are full of places that look alike. The cure was to demand much stronger evidence. The full story is in [lessons learned](../docs/lessons.md).

This project uses `slam_toolbox`, a widely used open-source package, for this step.

Next: [Path planning](06-planning.md)
