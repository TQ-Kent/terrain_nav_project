# Project focus: pathfinding and obstacle avoidance

## Why we are changing

Our supervisor said the project has grown out of scope. We are going back to the baseline: **one robot, simple maps,
pathfinding and obstacle avoidance.** Complicated maps, AI detection and multi-robot work are paused.

## Main question

Which planner and controller combination works best in which environment, and can we do better by combining them or by
adapting to the surroundings?

## Goals

1. **Understand** how each algorithm works, well enough to explain it without the code.
2. **Understand the relation between planner and controller.** The planner finds the route; the controller follows it
   and avoids obstacles. Does a good planner still fail with the wrong controller?
3. **Compare** the algorithms on the same tests and show pros and cons with data.
4. **Contribute something of our own** on top of what Nav2 already provides.

## Algorithms to compare

All are already available in Nav2.

| Role | Algorithms |
|---|---|
| Global planner (finds the route) | NavFn (Dijkstra/A*), Smac 2D (A*), Smac Hybrid-A*, Theta* |
| Local controller (follows it, avoids obstacles) | DWB (dynamic window), Regulated Pure Pursuit, MPPI, Graceful |

## Tests

Start simple: one robot, a start and a goal.

**Maps by obstacle density:** thin (few obstacles), normal, dense.

**Obstacle types**, one per small scenario:

- wall
- thin pole
- narrow gap
- cluster of small objects
- moving obstacle

**Measured in every run:** reached the goal (yes/no), time, path length, closest distance to an obstacle, collisions,
number of times stuck, planning time. Each setup is repeated at least 10 times.

## Plan

1. **Baseline:** one robot on one simple map, every planner and controller pair runs.
2. **Compare:** all pairs on the three densities and the obstacle scenarios.
3. **Analyse:** pros and cons of each in each scenario, with tables and charts, and why it happens.
4. **Improve:**
   - *Combine:* choose the planner and controller to suit the environment.
   - *Distance aware:* change the safety distance with speed and crowding instead of keeping it fixed.
5. **Check:** does our change beat the best single combination on the same tests?

## Our contribution (to confirm with the supervisor)

- A fair, repeatable comparison across obstacle density and obstacle type.
- A rule for switching algorithms based on the environment.
- An adaptive safety distance. Nav2 already scales some distances with speed, so we must show what ours adds.

## Work split (4 people)

Everyone studies and explains their own algorithms.

| Person | Owns |
|---|---|
| 1 | Test maps and obstacle scenarios |
| 2 | Global planners |
| 3 | Local controllers |
| 4 | Test automation, data and charts |

Step 4 (improve) is shared: persons 2 and 3 on combining, persons 1 and 4 on distance awareness.

## Open questions for the supervisor

- Is comparing Nav2's algorithms enough, or must we implement one ourselves?
- Are moving obstacles in scope?
- Is a simple simulator acceptable, or should the results come from Unity?
