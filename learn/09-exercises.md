# Lesson 9: Exercises

1. **Greedy.** In `choose()`, set `size_weight` to 0 so that the nearest frontier always wins. Is the journey longer or shorter?
2. **New building.** Change the walls in `scout/world.py`. Run the tests first, then the simulation.
3. **Narrow door.** Make one doorway 0.45 m wide. What should happen? What does?
4. **Short sight.** Reduce the lidar range from 6 m to 2 m in `urdf/scout.urdf.xacro` and `config/slam.yaml`.
5. **See a false loop closure.** Set `loop_match_minimum_chain_size` to 10 and `loop_match_minimum_response_fine` to 0.45 in `config/slam.yaml`, then run several seeds.
6. **Worse wheels.** Raise the 3% wheel error in the robot model to 10%. When does mapping fail?
7. **Two robots.** How would you share frontiers between two robots so that they do not both go to the same one?
