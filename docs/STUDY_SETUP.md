# Study setup in detail

Detailed answers to the tester's questions (`others/TESTER_INFO_REQUEST.md`), taken from the code and configuration in this repository.
Where something was not measured or not decided, it says so. The study itself is in [FINAL_REPORT.pdf](FINAL_REPORT.pdf)
and [ANALYSIS_PLAN.md](ANALYSIS_PLAN.md); the raw data is in [`data/final_study/`](../data/final_study/).

## 1. Repository, versions and configuration

| Question | Answer |
|---|---|
| Repository | `https://github.com/TQ-Kent/terrain_nav_project`, branch `baseline/pathfinding` (public). |
| Environment | Ubuntu 24.04, ROS 2 **Jazzy**, Nav2 **1.3.13** (`ros-jazzy-navigation2 1.3.13-1noble`), Python 3.12, Unity 6000.0.84f1. `ROS-TCP-Endpoint` is a git submodule (commit `e9537d5`). |
| Nav2 parameter files | The base file is [`terrain_navigation/config/nav2_params.yaml`](../ros2_ws/src/terrain_navigation/config/nav2_params.yaml). Settings shared by every planner and controller are in [`terrain_nav_bringup/config/nav.yaml`](../ros2_ws/src/terrain_nav_bringup/config/nav.yaml). At launch `nav_config.py` writes the two together into one temporary file, so **the effective speeds are those in `nav.yaml`** (0.5 m/s, 1.5 rad/s); the 0.26 m/s values left in `nav2_params.yaml` are overwritten. |
| Controller settings | Every controller keeps its Nav2 (or the teammate's) default values from `nav2_params.yaml`; only the speed and acceleration limits are set from `nav.yaml`. Nothing was tuned. |
| How the teammate controllers run | As a **standalone ROS 2 node** ([`team_controllers/node.py`](../ros2_ws/src/team_controllers/team_controllers/node.py)), not a Nav2 plugin. Nav2 still plans (`/plan`) and decides when the goal is reached; the node publishes `cmd_vel_nav`, which goes through Nav2's velocity smoother and collision monitor to `/cmd_vel`, exactly like Nav2's own controllers. |
| LiDAR-only fixed/moving classifier | [`scan_walls.py`](../ros2_ws/src/team_controllers/team_controllers/scan_walls.py). Lidar points (in the odom frame) go into a grid of 0.08 m cells; a cell seen occupied in at least 70 % of the scans of the last 2 s is *fixed*, other points are *moving*; whole objects are judged together (a jump of 0.35 m separates objects). [`tracker.py`](../ros2_ws/src/team_controllers/team_controllers/tracker.py) then follows the moving points. Known limits: a wall that was hidden behind a mover looks moving for about 1 s; a mover slower than about 0.05 m/s reads as fixed. This is the rule the study used; it was changed on 28 December 2026 (see [CONTROLLERS.md](CONTROLLERS.md)), so newer runs of these controllers are not comparable with the study. In Unity the study also placed the points with a pose up to 0.07 s off, which made walls look moving during turns (fixed the same day). |
| "Copy check: 0 difference" | [`tools/check_against_teammate.py`](../tools/check_against_teammate.py) cuts the code blocks out of the teammate's `others/*_ALGORITHM.md` files, and runs them and our `team_controllers/*.py` on the same 1500 random situations (pose, route, walls, obstacles). It compares speed and turn commands and the tracker's output. It checks the controllers' decision code and the tracker only, **not** `scan_walls.py` (new, lidar-only) and not the ROS wiring. The `others/` folder is not in git. Since 28 December 2026 AdaptiveHybrid has three changes of ours, which the check switches off first. |
| PurePursuit floor | [`pure_pursuit.py`](../ros2_ws/src/team_controllers/team_controllers/pure_pursuit.py): our RPP code with the obstacle check replaced by "nothing is ever near" (`gap()` returns 10 m). No YAML override. It runs as the same node, so it sits behind the velocity smoother and the **collision monitor, which stays enabled for every controller**. |
| Collision monitor | One `FootprintApproach` polygon (the local costmap's published footprint, a circle of 0.22 m), `time_before_collision` = max(0.4, 0.31 m / max speed) = 0.62 s at 0.5 m/s, 0.1 s simulation step, source `scan` (heights 0.15 to 2.0 m, at least 6 points). |

## 2. Robot

| Question | Answer |
|---|---|
| Speeds | 0.5 m/s forward, 1.5 rad/s. **Reverse is limited to 0.1 m/s** (`max_reverse`): MPPI (`vx_min`) and the velocity smoother allow it, DWB has `min_vel_x = 0`. The robot itself caps at 1.0 m/s and 2.0 rad/s. There is no separate minimum speed. |
| Accelerations | 1.5 m/s² linear, 3.2 rad/s² angular, for acceleration and deceleration, in the controllers and the velocity smoother. The Python plant accelerates at up to 4.0 m/s² and 12 rad/s² with a turn efficiency of 0.93; these were matched to Unity's wheel drive with `tools/check_parity.py`. |
| Rates | Controller 10 Hz (the teammate node also 10 Hz, `DT = 0.1`); local costmap 5 Hz; global costmap 1 Hz; planner: the default Nav2 tree replans at 1 Hz; `/odom` 20 Hz; `/scan` 10 Hz; `/clock` 50 Hz; Python simulator step 0.02 s; Unity fixed timestep 0.02 s. Lidar `range_min` 0.12 m, `range_max` 3.5 m, 360 beams. |
| Geometry | Scoring (contact and clearance) uses the body rectangle on the axle: 0.069 m in front, 0.197 m behind, 0.153 m each side (`scenario.py`). Nav2's costmaps use `robot_radius` 0.22 m (a larger circle than the body); the teammate's controllers use a radius of 0.17 m. Lidar 0.064 m behind the axle at 0.122 m height. Wheel track 0.288 m, wheel radius 0.033 m. |
| Why 0.5 m/s | It was kept from the earlier study as the baseline and was set by the project owner; it is not derived from the hardware. A real Waffle Pi does 0.26 m/s and 1.82 rad/s. A first study at 0.26 m/s exists but is archived and never mixed with this one. |

## 3. Maps

The four study maps are defined only by [`scenarios/*.json`](../ros2_ws/src/terrain_nav_bringup/scenarios/). The Python simulator reads the file,
the Unity builder (`TerrainNav > Choose Map...`) builds the scene from the same file, and the Nav2 occupancy map is written from it at launch
(`scenario.write_map`, **0.05 m per cell**). So there are no stored `.pgm` files. All coordinates are in metres in the map frame; the robot starts
at the origin (0, 0) heading along +x in every map.

| Map | Bounds x | Bounds y | Goal (before jitter) | Fixed objects (centre x, y; size w x h or radius) |
|---|---|---|---|---|
| `moving` | -1.2 to 6.8 | -3.5 to 3.5 | (5.6, 0) | 4 outer wall boxes only (walls 0.2 m thick); open yard. |
| `course` | -0.975 to 8.775 | -3.5 to 3.5 | (7.8, 0) | outer walls 0.2 m thick; a short wall at x = 2.21 (y = -1.7 to 1.7), so the robot goes around it; a long wall at x = 4.42 with a **0.8 m doorway at y = -1.4 to -0.6**; 4 blocks past the door at (5.265, 0.1) 0.26 x 0.4, (5.33, -2.2) 0.325 x 0.3, (5.98, -0.9) 0.3 x 0.5, (5.915, 1.4) 0.325 x 0.4; 14 round poles: 3 of radius 0.03, 6 of 0.1, 1 of 0.15, 4 of 0.2 (listed in the JSON). |
| `arena_p6_slow` | -1.302 to 11.178 | -6.4 to 6.4 | (9.858, 0) | outer walls 0.4 m thick; two walls at y = ±1.46, x = 5.418 to 9.258 forming a **corridor 2.52 m wide**. |
| `arena_p7_fast` | -1.302 to 11.178 | -6.4 to 6.4 | (9.858, 0) | outer walls 0.4 m thick; two walls at y = ±2.01, x = 5.253 to 9.363 forming a **corridor 3.62 m wide**. |

The exact boxes and poles are in the JSON files (`boxes`, `circles`).

- **Unmapped obstacles:** none of the four study maps has any (the `unmapped` list is empty or absent). The small dots on the left of `course` are 3 mapped poles of radius 0.03 m, which are in the Nav2 map and in the lidar scan.
- **Start and goal:** start (0, 0, yaw 0). Goal tolerance `xy_goal_tolerance` 0.25 m; `yaw_goal_tolerance` is set to 6.3 rad, so the final heading does not matter. The seeded goal jitter moves the goal sideways along **y** by up to 0.3 m, and never closer than 0.35 m to a wall.
- **Excluded maps:** all other scenario files (`wall`, `gap`, `dense`, `normal`, `pole`, `thin`, `cluster`, `arena_p1` to `p5`, `p8`) are still in the folder for tests and demos. Static-only maps were tested in an earlier study (0.5 m/s, old map-aware controllers, not in this report). The final study uses only the four moving-obstacle maps, as decided by the project owner.

## 4. Moving obstacles

| Question | Answer |
|---|---|
| Shape and size | Upright cylinders (tall in Unity, so the lidar sees the straight side). Radius 0.2 m on `moving` and `course`, 0.3 m on the arenas. |
| Tracks | A straight line between two points, back and forth ("ping-pong") at constant speed, no pause or acceleration at the ends (`scenario.mover_position`). Movers start when the robot has travelled 0.05 m. |
| Base speeds and tracks | `moving`: (2.0, -1.8) to (2.0, 1.8) at 0.2 m/s; (3.84, 1.8) to (3.84, -1.8) at 0.15. `course`: (6.76, -1.8) to (6.76, 1.8) at 0.2; (7.28, 1.8) to (7.28, -1.8) at 0.15. `arena_p6_slow`: (2.412, -2.03) to (2.412, 2.92) at 0.12; (4.008, 2.56) to (5.07, -2.92) at 0.15; (8.826, 0) to (5.226, 0) at 0.12. `arena_p7_fast`: (2.628, -3.55) to (2.628, 4.49) at 0.3; (4.662, 3.7) to (4.662, -4.54) at 0.5; (9.048, 0) to (5.226, 0) at 0.3. |
| Unity physics | Kinematic rigid bodies moved with `MovePosition` in `FixedUpdate`. The robot is an articulation body, so it cannot push a mover; a contact blocks the robot. The Python simulator has **no contact physics**: the robot can overlap an obstacle, and that is what a negative gap shows. |
| Seeds | Each trip is drawn from its seed with `random.Random(seed * 100 + attempt)`: every mover's start offset is uniform over one lap, its speed is multiplied by 0.85 to 1.15 and never above 0.5 m/s, and the goal moves by up to ±0.3 m in y. Up to 20 draws are tried until a search finds the trip solvable (`scenario.solvable`, a time-stepped grid search where the robot may wait). **The sampled values for every seed are in `data/final_study/seeds_*.csv`.** |
| Mover speed choice | The fastest mover was set equal to the robot's top speed (0.5 m/s) at the project owner's instruction, so that "as fast as the robot" is the hardest case. The link to real deployment obstacle speeds (for example walking people) was not established. |

## 5. Costmaps, behaviour tree, metrics

| Question | Answer |
|---|---|
| Costmaps | Local: rolling window 6 x 6 m, 0.05 m, 5 Hz, obstacle + inflation layers. Global: static + obstacle + inflation, 0.05 m, 1 Hz. Both: `robot_radius` 0.22 m, inflation radius 0.55 m, cost scaling 3.0, obstacle layer on `/scan` with marking and clearing on, `raytrace_max_range` 3.5 m, `obstacle_max_range` 3.3 m, min range 0.12 m, `inf_is_valid` true. |
| Behaviour tree | The Nav2 Jazzy default `navigate_to_pose_w_replanning_and_recovery` tree, unchanged: replans at 1 Hz, recoveries are clear costmaps, spin 1.57 rad, wait 5 s, back up 0.30 m, up to 6 retries. Progress checker: 0.15 m of movement within 10 s, otherwise Nav2 starts its recoveries. |
| The "about 33 s" give-up of AdaptiveHybrid | **Not a Nav2 timeout.** The benchmark ends a trip as failed when the robot stays within 0.3 m of one spot for 20 s (`STUCK_TIME`, `STUCK_DIST` in `tools/benchmark.py`). The Unity trips (`NavFn + AdaptiveHybrid`, `course`, seeds 102 and 104) show this: stopped for 17 to 18 s, one Nav2 recovery, and a last-20-s movement of 0.29 m. The overall limit is 90 s of simulated time (and 270 s wall time). |
| `contact` | One event each time the body rectangle's gap to the nearest obstacle (static, unmapped or a mover at that moment) goes from above to at most **0.005 m** (`TOUCH`). It counts entries from the pose stream the benchmark sees (`/odom`, exact), **not** Unity collider events. A robot that sits pressed against something and jitters in and out of the 5 mm band counts many events: that is how one `NavFn + RPP` Unity trip reached 54. Use "trips with contact" for safety, not the event count. |
| `closest gap` | The smallest signed gap over the whole trip. Negative means the body overlapped an obstacle (Python has no contact physics, Unity's articulation sinks a little). |
| `looped` | After dropping samples that moved less than 0.05 m, the path comes back within 0.3 m of a point it left at least 2 m of driving earlier (`scenario.looped`). |
| `not reached` | The goal was not reached within 90 s of simulated time, or the stuck rule above fired, or Nav2 reported failure. |
| `clean` | Reached, no contact, no loop. |

## 6. Simulators, parity, raw data

| Question | Answer |
|---|---|
| Python simulator | [`python_sim/sim.py`](../ros2_ws/src/python_sim/python_sim/sim.py): publishes `/clock`, TF, `/odom`, `/scan`, drives from `/cmd_vel` with Unity's speed caps and a 0.5 s command timeout; paces itself on the wall clock. Not modelled: wheel slip, contact physics, frame jitter. |
| Unity bridge | Unity ROS-TCP-Connector with the `ROS-TCP-Endpoint` node (submodule), over TCP. Unity publishes `/clock`, `/odom`, TF and `/scan`; physics step 0.02 s. |
| Parity | `tools/check_parity.py --editor --scenario <map>`: same scenario and velocity commands, no Nav2. Result: lidar median difference 0.001 to 0.002 m; the end position after a 10 s drive differs by 0.14 m on `moving` and 0.11 m on `arena_p7_fast` (target 0.10 m). **Mover trajectories were not compared** between the simulators; only the first lidar scan, which sees the movers at the start. |
| Unity start retries (10 of about 70 attempts) | **Cause not found.** Known: the collision monitor stays "invalid source" for about 12 s after Nav2 turns active, so Unity waits 15 s before the first plan; the failed attempts timed out at 180 s waiting for Nav2 or the simulator. Every failed attempt's launch log is kept in `failed/` of the run folder (not in git). A retry restarts the whole trip with the same seed, so results are not affected. |
| Raw data (in git) | [`data/final_study/`](../data/final_study/): `runs_python.csv` (272 trips), `runs_unity.csv` (60 trips) and `runs_vfh.csv` (160 extra VFH trips, seeds 15 to 24), the seed tables, and the driven paths (`paths_*.tar.gz`: `t, x, y, yaw, v, gap` of every trip). Made with `tools/export_study_data.py`. |
| Analysis scripts | `tools/make_report.py` (tables, charts, paired test), `tools/power.py` (trips needed), `scenario.solvable` in `terrain_nav_bringup/scenario.py` (solvability search, tested in `test/test_scenario.py`). |
| Not in git | The launch logs of failed attempts, and the teammate's `others/` files. The `VO_TTC` calibration rows (seeds 1 to 10) are in the local `results/` and can be regenerated with the commands in `DEVELOPMENT.md`. |
