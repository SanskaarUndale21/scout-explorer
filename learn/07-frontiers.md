# Lesson 7: Deciding where to go: frontiers

How do you explore a building without missing anything?

**Go to the edge of what you know.** A **frontier** is a free square next to an unknown one. Standing there, you are bound to see something new.

![steps](../docs/images/exploration_steps.png)

## The steps

1. **Find** every free square that touches an unknown one.
2. **Group** touching squares. Ignore tiny groups, which are usually noise.
3. **Check** which can be reached, keeping a safe distance from walls.
4. **Choose** one.
5. **Drive** there, watching the map. If the frontier disappears on the way, because the laser has already seen past it, choose again at once.
6. **Repeat** until none is left. Then go home.

## Which one first?

Always taking the nearest avoids long trips. Always taking the biggest reveals more. Scout takes the smallest value of `distance - 0.6 x size`, so a large opening is worth a detour.

## Knowing when to stop

If no reachable frontier remains, everything that can be reached has been seen. The idea was published by Brian Yamauchi in 1997 and is still widely used.

The reasoning is only as good as the map. If the map contains a false wall, the robot stops early and is certain that it has finished.

**See it in the code:** `find_frontiers()` and `choose()` in `scout/frontier.py`. The last test in `test/test_frontier.py` explores the whole building in 3 seconds, without a simulator.

Next: [ROS 2](08-ros2.md)
