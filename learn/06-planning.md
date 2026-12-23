# Lesson 6: Finding a way: path planning

## Shortest path on a grid

Imagine pouring water at the robot's square. It spreads to the neighbours, then to their neighbours. Write down how long it took to reach each square. From any goal, walk back along falling numbers and you have the shortest path.

That is **Dijkstra's algorithm**. It always finds the shortest path if there is one. If the water never reaches a square, the robot cannot get there.

**See it in the code:** `distances()` in `scout/frontier.py`, about 15 lines.

## Global and local

Two planners share the work:

- The **global planner** finds a route on the whole map.
- The **local controller** follows it, many times per second.

Scout uses **pure pursuit** for following: look at a point on the path about half a metre ahead, and steer along an arc towards it. It is how a person drives a car, by looking ahead and not at the bonnet.

## When things go wrong

If the robot makes no progress, Nav2 tries simple recoveries: turn, wait, back up. If the goal still cannot be reached, the explorer remembers it and picks another.

Nav2 is a standard ROS package. The choice of goals is this project's own.

Next: [Frontiers](07-frontiers.md)
