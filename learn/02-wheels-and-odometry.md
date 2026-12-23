# Lesson 2: Wheels and odometry

Scout has two driven wheels, side by side, and small sliding supports front and back. This is called **differential drive**.

- Both wheels at the same speed: straight ahead
- One faster: a curve
- Opposite directions: turning on the spot

## Counting turns

Count how far each wheel has rolled and you can work out how the robot moved:

```
forward = (left + right) / 2
turn    = (right - left) / distance between the wheels
```

Adding up these small steps gives a position. This is **odometry**.

## Why it is never enough

Each step has a small error, and the errors add up. Turning errors are worst. If the robot believes it faces 5 degrees away from the truth, then after 10 metres it is almost 1 metre off.

![scores](../docs/images/scores.png)

The orange line on the right shows odometry alone. The blue line shows position corrected with the laser.

## A lesson from the simulator

In early runs the odometry was wildly wrong, and wrong by a different amount each time. The wheels were flat cylinders 3 cm wide. The simulator let them rest on either edge, at random. That changed the effective distance between the wheels, which is in the turning formula above. Rounded contact shapes fixed it.

The model now has a fixed 3% error in that distance, because no real robot is measured perfectly.

Next: [Seeing with a laser](03-laser.md)
