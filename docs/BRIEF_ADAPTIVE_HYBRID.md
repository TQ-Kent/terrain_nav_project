# Brief: make AdaptiveHybrid faster

Cleaned-up version of the task for the branch `improve/adaptive-hybrid-speed`.

## Goal
The team chose **AdaptiveHybrid** (planner: **NavFn**, fixed for now). It is the safest pair
(0 contacts in 36 trips) but slow (about 30 s, against 18 s for ThetaStar + RPP) and it can freeze at a narrow doorway.
The aim is to make it move faster without losing safety. This week each part of the controller is analysed on its own:
VO dodge, WAIT, RPP cruise and MPPI "unstuck". Our part is **MPPI**.

## Tasks
1. Clean up old artifacts, docs and logs; commit and push; start the new branch. (done)
2. `docs/MPPI.md`: a short explanation of MPPI, recommended optimisations and tests, and whether a better controller exists for each mode.
3. A demo map with several moving obstacles and **no static obstacles**. Obstacle movement must cover the whole map, so the robot cannot reach a clear path by going to the edge. Two maps: 6 movers and 10 movers.
4. A demo-ready Unity scene that shows the robot's decision and path plan live (mode, trigger, NavFn plan, local trajectory, mover predictions, lidar range), easy to start, with Pause/Resume, Restart and endless trips. If Unity runs badly, fall back to RViz.

## Constraints
- Changes to the robot, lidar or a scenario are made in both simulators and checked with `tools/check_parity.py`.
- Scenes are changed through the Unity Editor or `BuildScenarioScene.cs`.
- Keep the code simple; update the docs in the same change.
- `unity_project/Assets/PlantSite/` and the team's PDF reports are never committed (public repo).
- AdaptiveHybrid has three changes since 28 December ([CONTROLLERS.md](CONTROLLERS.md)); the team's improvement plan is tested later with its protocol
  (Python seeds 1-10, then 1-30, then Unity 101-110; paired; 0 contacts and a lower time).
