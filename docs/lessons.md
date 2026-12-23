# What went wrong, and what fixed it

## 1. The robot that saw nothing

**Symptom.** At the start the robot picked goals right in front of itself, arrived, and got stuck.

**Cause.** `slam_toolbox` only adds a scan to the map after the robot has moved. A robot that has not moved has almost no map, so the nearest frontier is under its nose.

**Fix.** Turn once on the spot at the start, add scans after 12 cm of movement instead of 25 cm, and ignore goals closer than half a metre.

## 2. The false loop closure

**Symptom.** The robot announced that it had finished with 73% of the floor mapped. Its position error had been under 6 cm for 86 seconds, then jumped to 99 cm in one step.

![false loop closure](images/false_loop_closure.png)

*The doorway to the room at top right is walled off from 91 s onward, and walls are smeared or doubled.*

**Cause.** Fix number 1 had a side effect. The mapper accepts a loop closure when enough scans in a row agree. Ten scans used to cover several metres. With scans every 12 cm they covered about one metre, and one metre of corridor looks like any other. The mapper matched the wrong piece and drew a wall across a doorway.

**Fix.** Require 40 scans, about 5 metres, with much closer agreement, and search a smaller area.

## 3. Unlucky wheels

**Symptom.** After fix 2, two of three runs were excellent. The third was lost by several metres from the first turn.

**Cause.** The wheels were modelled as flat cylinders 3 cm wide. The physics engine let each rest on its inner or outer edge, at random. The distance between the contact points varied by up to 11%, and so did every turn. In the bad run the heading was wrong by more than 30 degrees during the first spin, beyond the 20 degrees that the scan matcher searches.

Straight-line distance was accurate to 0.1% throughout. That contrast pointed to the wheel spacing.

**Fix.** Rounded contact shapes. A fixed 3% error in wheel spacing was then added on purpose, to keep the odometry realistic.

## What we took from it

- **Measure against the truth.** The robot reported success in every one of these runs. Only the comparison with the real floor plan showed otherwise.
- **Run it more than once.** A single good run would have hidden problem 3.
- **A fix can cause the next problem.** Number 2 came directly from number 1.
