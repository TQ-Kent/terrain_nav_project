# Pathfinding and obstacle avoidance comparison

One robot (TurtleBot3), simple maps, ROS 2 Jazzy / Nav2. We compare 4 global planners and 4 local controllers, in a
Python simulator and in Unity. The goals are in [idea.md](docs/idea.md).
**How the code works: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md). How to develop: [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md). Every file explained: [docs/CODE_GUIDE.md](docs/CODE_GUIDE.md). How the pair is chosen: [docs/SELECTION.md](docs/SELECTION.md).**

| | Algorithms |
|---|---|
| Planner (finds the route) | `NavFn`, `Smac2D`, `SmacHybrid`, `ThetaStar` |
| Controller (follows it, avoids obstacles) | `DWB`, `RPP`, `MPPI`, `Graceful` (also `AdaptiveHybrid`, `VO_TTC`, `StopWait`, `VFH`, `APF`: a teammate's; [how each works](docs/CONTROLLERS.md)) |

## Setup

Needs Ubuntu 24.04 with ROS 2 Jazzy and Nav2 (`ros-jazzy-navigation2`, `ros-jazzy-nav2-bringup`) and `python3-scipy`
for the tests. Unity 6000.0.84f1 is only needed for the Unity runs.

```bash
git clone --recurse-submodules <repo> && cd <repo> && git switch baseline/pathfinding
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash && cd ..
```

Run every command below from the repository root, after `source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash`.

## Watch one run

```bash
ros2 launch terrain_nav_bringup bringup.launch.py scenario:=gap planner:=Smac2D controller:=RPP
```
Add `auto_goal:=true` to drive to the map's own goal without clicking.

**Demo** (AdaptiveHybrid + NavFn, endless trips among moving obstacles, decisions shown live in Unity with Pause and Restart):
`tools/demo.sh` (6 movers), `tools/demo.sh 10`, `tools/demo.sh dense unity Swerve` (20 posts, 7 movers, smooth dodging), or `tools/demo.sh 6 python` for RViz. Open the Unity project first; the script presses Play.
RViz opens. Click **2D Goal Pose** and click on the map; the scenario's own goal is the green disc in Unity (x = 7, y = 0; x = 12 on `course`).

For Unity, add `sim:=unity`, open `unity_project/Assets/Scenes/Scenario.unity` and press Play. To choose the map Unity
shows, use the menu **TerrainNav > Choose Map...** before pressing Play, and pick the same one as `scenario:=` (it shows
`normal` until you choose). The map's name is in the bottom-left corner; red poles are not in the planner's map, and
orange lines show where obstacles move.

Other ROS commands need the same network settings as the launch:
`export ROS_DOMAIN_ID=44 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOCALHOST_ONLY=0`

## Run the benchmark

```bash
python3 tools/benchmark.py --planner Smac2D NavFn --controller RPP DWB --scenario gap wall --trials 3
python3 tools/report.py
```
Add `--rviz` to watch each run (RViz takes computer power, so leave it off for numbers you report). In the Python
simulator RViz also draws the real obstacles: red ones are not in the planner's map, orange ones move.
Add `--sim unity` to run in Unity (editor closed, or add `--editor`). Rows are added to `results/runs.csv`, so an
interrupted run keeps what it finished. Without any filters it runs 16 pairs x 9 scenarios x 10 trials, about a day:
split it between computers and give `report.py` all the CSV files.

| Column | Meaning |
|---|---|
| `reached` | 1 if the robot arrived within the time limit (`--timeout`, 90 s); a robot standing still for 20 s fails sooner |
| `time_s`, `path_m` | simulated time and distance driven |
| `min_clearance_m` | smallest gap between the robot's body and any obstacle |
| `collisions` | number of times the robot touched something |
| `recoveries` | times Nav2 had to back up, spin or wait to get unstuck |
| `planning_ms` | time to get the first path, measured from outside the planner |
| `variant` | what was changed for the run: `adaptive` (from `--adaptive`) and any `--set` values; empty for the baseline |
| `avg_speed` | distance driven / time (m/s) |
| `near_pct`, `stopped_s` | share of the time closer than 10 cm to an obstacle; time standing still |
| `accel`, `turn_accel` | how much speed and turning change per second: lower is smoother |

Trip number 2, 3, ... starts the moving obstacles further along their tracks, the same for every algorithm. Trips that
are already in the CSV are skipped, so repeat the command to finish an interrupted run. Each path is saved in `paths/`.

All pairs share the settings in `ros2_ws/src/terrain_nav_bringup/config/nav.yaml`. Per-algorithm settings are in
`ros2_ws/src/terrain_navigation/config/nav2_params.yaml`.

## Scenarios

`thin`, `normal`, `dense` (obstacle density), `wall`, `pole`, `gap`, `cluster`, `moving` (obstacle types) and `course`
(all of them on one longer map), in `ros2_ws/src/terrain_nav_bringup/scenarios/`. The study uses only the four with moving obstacles:
`moving`, `course`, `arena_p6_slow` and `arena_p7_fast` (the benchmark's default); the fastest mover goes as fast as the robot (0.5 m/s). The eight harder `arena_*` maps
rebuild a study of ours in Nav2; the benchmark runs them only when named. One file drives both simulators:

```json
{"bounds": {"x_min": -1.5, "x_max": 8.5, "y_min": -3.5, "y_max": 3.5},
 "goal": {"x": 7.0, "y": 0.0},
 "boxes":   [{"x": 3.5, "y": 0.0, "w": 0.2, "h": 3.6}],
 "circles": [{"x": 2.0, "y": 1.0, "r": 0.1}],
 "unmapped": [{"x": 3.0, "y": 0.0, "r": 0.1}],
 "movers":  [{"r": 0.2, "x0": 4.0, "y0": -1.8, "x1": 4.0, "y1": 1.8, "speed": 0.4}]}
```
Metres; the robot starts at (0, 0) facing +x, and +y is to its left. `unmapped` circles are seen by the lidar but
are not in the planner's map. Outer walls are ordinary boxes. To add a
scenario, copy a file, edit it and rebuild (`colcon build`).

![The course map](docs/images/course_map.png)

## How alike are the two simulators?

`python3 tools/check_parity.py` gives both the same commands and compares them. Measured on 2026-12-10, scenario `wall`:

| | Difference |
|---|---|
| Lidar range, median | 0.001 m |
| Position after a 10 s drive | 0.056 m |

The Python simulator does not model contact physics: when the robot hits something it simply stops. Use it for the bulk
of the runs and confirm important results in Unity.

## Tests

`tools/run_tests.sh` (ROS tests and Unity tests; close the Unity editor first).

## The earlier project

The multi-robot plant-site demo is kept in the branch `archive/multirobot-plant` (tag `archive-multirobot-plant`):

```bash
git switch archive/multirobot-plant     # then rebuild ros2_ws
```
