# Answers to the tester's information request

Item by item, in the order of `TESTER_INFO_REQUEST.md`. Detail and the exact tables are in [STUDY_SETUP.md](STUDY_SETUP.md);
the study is in [FINAL_REPORT.pdf](FINAL_REPORT.pdf); the raw data is in [`data/final_study/`](../data/final_study/).
"Not found" or "not done" is stated where that is the true answer.

## 1. Repository, controller code and Nav2 configs

- [x] **Repository:** `https://github.com/TQ-Kent/terrain_nav_project`, branch `baseline/pathfinding`, public, nothing to grant.
- [x] **Versions:** Ubuntu 24.04, ROS 2 **Jazzy**, Nav2 **1.3.13** (`ros-jazzy-navigation2 1.3.13-1noble`), Python 3.12, Unity 6000.0.84f1; `ROS-TCP-Endpoint` submodule at `e9537d5`. Setup commands: `README.md`.
- [x] **Nav2 YAML:** `ros2_ws/src/terrain_navigation/config/nav2_params.yaml` (base) plus `ros2_ws/src/terrain_nav_bringup/config/nav.yaml` (shared overrides, win over the base). They are merged at launch by `nav_config.py`; the effective speed is 0.5 m/s, 1.5 rad/s. No controller was tuned.
- [x] **Teammate controllers and LiDAR-only wrapper:** `ros2_ws/src/team_controllers/` (one file per controller). They run as a **standalone ROS 2 node** (`node.py`) that publishes `cmd_vel_nav`, not as Nav2 plugins; Nav2 plans and judges the goal. The fixed-versus-moving classifier is `scan_walls.py` (0.08 m grid, 2 s window, a cell occupied in 70 % of scans is fixed, objects judged whole) plus `tracker.py`. The "0 difference" check (`tools/check_against_teammate.py`) compares our controller and tracker code with the code blocks of the teammate's `others/*_ALGORITHM.md` on 1500 random situations; it does not cover `scan_walls.py` or the ROS wiring.
- [x] **PurePursuit floor:** `pure_pursuit.py`: the RPP code with the obstacle check replaced by "nothing is near". No YAML override. The collision monitor (one footprint-approach polygon, 0.62 s look-ahead) is enabled for **every** controller, so the floor shows what that safety layer alone does.

## 2. Robot kinematics, geometry and sensor

- [x] **Minimum speeds and reversing:** reverse allowed up to 0.1 m/s (MPPI and the velocity smoother); DWB `min_vel_x` = 0; turning ±1.5 rad/s; no other minimum speeds. The robot hardware cap is 1.0 m/s and 2.0 rad/s.
- [x] **Accelerations:** 1.5 m/s² (accelerate and brake), 3.2 rad/s², in the controllers and the velocity smoother. The simulators' own plant limits are 4.0 m/s² and 12 rad/s² (Python, matched to Unity's wheel drive).
- [x] **Rates:** controller 10 Hz; planner replans at 1 Hz (default Nav2 tree); local costmap 5 Hz, global 1 Hz; `/odom` 20 Hz; `/scan` 10 Hz (360 beams, `range_min` 0.12 m, `range_max` 3.5 m); `/clock` 50 Hz; physics step 0.02 s in both.
- [x] **Geometry:** scoring uses a body rectangle (0.069 m ahead, 0.197 m behind, 0.153 m each side of the axle); Nav2 costmaps use a circle of `robot_radius` 0.22 m; the teammate's controllers use 0.17 m. Lidar 0.064 m behind the axle at 0.122 m height. Wheel track 0.288 m, wheel radius 0.033 m. Body height is not modelled in Python; in Unity it is the TurtleBot3 prefab mesh.
- [x] **Speed rationale:** 0.5 m/s and 1.5 rad/s are the project owner's baseline, not derived from the hardware (a real Waffle Pi: 0.26 m/s, 1.82 rad/s). A 0.26 m/s study exists, archived and never mixed in.

## 3. Maps

- [x] **Source files:** `ros2_ws/src/terrain_nav_bringup/scenarios/{moving,course,arena_p6_slow,arena_p7_fast}.json`. There are no stored `.pgm` files: the Nav2 occupancy map is written from the JSON at launch (0.05 m per cell). Unity builds the scene from the same JSON at Play (`ScenarioLoader.cs`; map chooser in `Editor/BuildScenarioScene.cs`; scene `Assets/Scenes/Scenario.unity`).
- [x] **Dimensions:** `moving` x -1.2 to 6.8, y ±3.5 (8.0 × 7.0 m); `course` x -0.975 to 8.775, y ±3.5; `arena_p6_slow` and `arena_p7_fast` x -1.302 to 11.178, y ±6.4 (12.48 × 12.8 m).
- [x] **Static objects and clearances:** exact lists in the JSON and the table in STUDY_SETUP.md section 3. Corridor widths: `arena_p6_slow` 2.52 m, `arena_p7_fast` 3.62 m; `course` has a 0.8 m doorway at y = -1.4 to -0.6 in the wall at x = 4.42, a short wall at x = 2.21, four blocks and 14 poles.
- [x] **Unmapped obstacles:** none in the four study maps. The small dots on the left of `course` are mapped poles of 0.03 m radius (they are in the map and in the lidar scan).
- [x] **Start and goal:** start (0, 0), heading +x. Goals: `moving` (5.6, 0), `course` (7.8, 0), arenas (9.858, 0). Goal tolerance 0.25 m, yaw tolerance ignored (6.3 rad). The ±0.3 m jitter is along y, kept at least 0.35 m from a wall.
- [x] **Excluded maps:** the other 13 scenario files stay in the folder for tests. Static maps were tested in an earlier, archived study; the final study uses only the four moving-obstacle maps by the owner's decision.

## 4. Moving obstacles

- [x] **Shape:** upright cylinders, radius 0.2 m (`moving`, `course`) or 0.3 m (arenas).
- [x] **Tracks and motion:** straight back-and-forth lines at constant speed, no pause or acceleration at the ends; start and end points in STUDY_SETUP.md section 4. Movers start once the robot has moved 0.05 m.
- [x] **Unity physics:** kinematic rigid bodies moved in `FixedUpdate`; the robot (articulation body) cannot push them, so contact blocks it. Python has no contact physics (the robot can overlap).
- [x] **Per-seed table:** `data/final_study/seeds_python.csv` (seeds 11 to 14) and `seeds_unity.csv` (101 to 105): goal, each mover's start offset and speed.
- [x] **Mover speed choice:** the fastest mover equals the robot's top speed (0.5 m/s) by the owner's instruction. Its link to real obstacle speeds was not established.

## 5. Costmaps, behaviour tree, collision monitor, metrics

- [x] **Costmaps:** both `robot_radius` 0.22 m, inflation 0.55 m, cost scaling 3.0; local rolling 6 × 6 m at 0.05 m, 5 Hz; global 1 Hz; obstacle layer on `/scan` with marking and clearing on, `raytrace_max_range` 3.5 m, `obstacle_max_range` 3.3 m.
- [x] **Behaviour tree and recoveries:** Nav2 Jazzy default `navigate_to_pose_w_replanning_and_recovery`, unchanged: clear costmaps, spin 1.57 rad, wait 5 s, back up 0.30 m. Progress checker: 0.15 m within 10 s. **The "about 33 s give-up" of AdaptiveHybrid is not Nav2:** it is the benchmark's stuck rule (robot within 0.3 m of one spot for 20 s ends the trip as failed). The overall limit is 90 s simulated.
- [x] **Collision monitor:** one footprint-approach polygon (local costmap footprint, circle 0.22 m), look-ahead 0.62 s at 0.5 m/s, source `scan`; enabled for all controllers including the teammate's.
- [x] **Metric definitions:**
  - **contact:** one event each time the body rectangle's gap to the nearest obstacle goes from above to at most 0.005 m, counted from `/odom` samples, not Unity collider events. A robot pressed against an obstacle can re-trigger it many times (one Unity trip had 54). Use "trips with contact".
  - **looped:** after dropping samples that moved under 0.05 m, the path returns within 0.3 m of a point it left at least 2 m of driving earlier.
  - **not reached:** goal not reached in 90 s simulated, or the stuck rule fired, or Nav2 reported failure.
  - **closest gap:** smallest signed gap over the trip; negative means the body overlapped an obstacle (no contact physics in Python).

## 6. Simulators, parity and raw outputs

- [x] **Simulator and bridge:** Python: `ros2_ws/src/python_sim/python_sim/sim.py` (publishes `/clock`, TF, `/odom`, `/scan`, paces on the wall clock; no slip or contact physics). Unity: ROS-TCP-Connector with the `ROS-TCP-Endpoint` node; fixed physics step 0.02 s; `/clock` from Unity time.
- [x] **Parity:** `tools/check_parity.py --editor --scenario <map>`. Lidar median difference 0.001 to 0.002 m; end position after a 10 s drive 0.14 m apart (`moving`) and 0.11 m (`arena_p7_fast`), target 0.10 m. **Mover trajectories were not compared.**
- [ ] **Unity start-retry root cause:** **not found.** Known: the collision monitor is "invalid source" for about 12 s after Nav2 starts (so Unity waits 15 s); failed attempts timed out at 180 s waiting for Nav2 or the simulator, 10 of about 70 attempts. Every failed attempt's launch log is kept locally in `failed/`; a retry reruns the trip with the same seed.
- [x] **Raw data and scripts:** `data/final_study/` (`runs_python.csv` 272 trips, `runs_unity.csv` 60, `runs_vfh.csv` 160 (the extra VFH test, seeds 15 to 24), seed tables, driven paths `paths_*.tar.gz`); `tools/make_report.py`, `tools/power.py`, `tools/export_study_data.py`; the solvability search is `solvable()` in `terrain_nav_bringup/scenario.py` with tests in `test/test_scenario.py`. The AdaptiveHybrid freezes on `course` seeds 12 (Python), 102 and 104 (Unity) and `moving` seed 14 (Python) are rows in those CSVs, with their paths. The `VO_TTC` calibration rows (seeds 1 to 10) are in the local, git-ignored `results/` and can be regenerated with the commands in `DEVELOPMENT.md`; the VO_TTC drop (36/39 in calibration, 12/16 in the final run) is **unexplained**.
