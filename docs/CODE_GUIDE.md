# Code guide: every file and how they connect

Five diagrams, each followed by the files in it. For folders see section 1, for the short overview
[ARCHITECTURE.md](ARCHITECTURE.md); to
change the code see [DEVELOPMENT.md](DEVELOPMENT.md).

Short names used below: **bringup** = `ros2_ws/src/terrain_nav_bringup/`, **Unity** = `unity_project/Assets/`.

Contents: [Folders](#1-folders) · [Starting a run](#2-starting-a-run) · [Simulators](#3-the-two-simulators) ·
[Driving](#4-the-driving-loop) ·
[Where the algorithms are applied](#where-the-algorithms-are-applied) · [Measuring](#5-measuring-and-checking) · [Other files](#other-files) ·
[Where to look](#where-to-look)

## 1. Folders

![The folders and how they connect](images/code_1_folders.png)

Only three things hold our own logic: `terrain_nav_bringup/` (Python), `unity_project/` (C#) and `tools/` (Python).
`terrain_navigation/` is a settings file. Nav2 and the Unity bridge are other people's code.

### Only on your computer

Git ignores these. The first group is made automatically and can be deleted when ROS and Unity are closed.

| Folder | Contains | Comes back when |
|---|---|---|
| `ros2_ws/build/`, `install/`, `log/` | The built ROS packages and build logs | `colcon build` |
| `unity_project/Library/` (about 1.7 GB), `Temp/`, `Logs/`, `UserSettings/` | Unity's imported copies, working files, logs, `scenario.txt` (the chosen map), your window layout | Unity opens the project (slow the first time) |
| `__pycache__/`, `.vscode/` | Python's compiled files, your editor settings | Python runs, VS Code |
| `results/` | Raw outputs of the studies (the small shareable part is `data/final_study/`) | **Do not delete** |

Not made automatically:

| Folder | Contains |
|---|---|
| `unity_project/Assets/PlantSite/` (115 MB) | Art for the archived multi-robot demo. Never commit it: third-party art |
| `others/` | The teammate's controller descriptions (`*_ALGORITHM.md`, read by `tools/check_against_teammate.py`), reports and papers |
| `.claude/` | AI assistant settings and skills |

## 2. Starting a run

![What happens when a run starts](images/code_2_startup.png)

| File | What it does | Uses | Used by |
|---|---|---|---|
| `bringup/launch/bringup.launch.py` | Reads the arguments (`scenario`, `sim`, `planner`, `controller`, `rviz`, `nav`, `adaptive`, `auto_goal`, `set`) and starts the simulator, map server, Nav2 servers and RViz. Uses ROS domain 44, this computer only. `SERVERS` lists the Nav2 programs. | `nav_config.py`, `scenario.py`, both settings files | you, `sims.py` |
| `bringup/terrain_nav_bringup/nav_config.py` | `merged()` applies `set:=` to `nav.yaml`. `nav2_params()` writes a temporary settings file, giving every controller the same speeds and tolerances. `default_algorithms()` puts your planner and controller in Nav2's default slots. `PLUGINS` maps the names you type to Nav2's. | `nav.yaml`, `nav2_params.yaml` | launch, `benchmark.py` |
| `bringup/config/nav.yaml` | Settings shared by all algorithms: speed, robot size, safety margin, goal tolerance. | | `nav_config.py` |
| `ros2_ws/src/terrain_navigation/config/nav2_params.yaml` | Every Nav2 setting: 4 planners, 4 controllers, both costmaps, recoveries, smoother, safety check. Speeds here are replaced at launch. | | `nav_config.py` |

**The point to remember:** the two settings files are never used directly. Each run gets a fresh temporary copy that
combines them.

## 3. The two simulators

![The Python and Unity simulators](images/code_3_simulators.png)

Either one answers the same question: given a drive command, where is the robot now and what does its lidar see? Nav2
cannot tell which one it is talking to.

### Python

| File | What it does |
|---|---|
| `bringup/terrain_nav_bringup/scenario.py` | All the geometry. `load()` reads a map file; `raycast()` computes the lidar; `clearance()` gives the gap between robot and obstacles; `mover_position()` moves obstacles; `looped()` says whether a path circled or doubled back; `write_map()` makes the Nav2 map (fixed obstacles only). The robot's size and lidar are constants at the top. |
| `ros2_ws/src/python_sim/python_sim/sim.py` | The simulator node. `on_cmd()` receives `/cmd_vel`; `step()` moves the robot and stops it at obstacles; `publish()` sends `/clock` (50 Hz), `/odom` and `/tf` (20 Hz), `/scan` and the obstacle markers `/world` for RViz (10 Hz). |

### Unity

| File | What it does |
|---|---|
| `Unity/Scripts/Demo/DecisionView.cs` | Draws the plan, the command's next 2 s, each tracked mover at its estimated size (now and in 2 s), the robot's body and safety radius, and the lidar range, from `/plan` and `/team_controller/decision`; moves the goal disc on `/demo/goal`. | `node.py` |
| `Unity/Scripts/Demo/DemoHud.cs` | The panel left of the map: mode and reason, Pause/Resume, Speed, Restart, legend. | `DecisionView.cs`, `ScenarioLoader.cs` |
| `Unity/Scripts/Scenario/ScenarioLoader.cs` | On Play, reads the same map file and builds boxes, poles (red if unmapped), moving obstacles and their tracks, and the goal marker; sizes the floor, frames the camera so the robot drives left to right, and keeps the left of the screen free for the panel; `Restart()` puts the robot and movers back at the start. ROS (x, y) is Unity (z = x, x = -y). |
| `Unity/Scripts/Kinematics/AGVController.cs` | Turns `/cmd_vel` into left and right wheel speeds. Stops after 0.5 s without a command. |
| `Unity/Scripts/Sensors/LaserScanSensor.cs` | The lidar: casts 360 rays and publishes `/scan`, and draws its 3.5 m range as a blue ring in the Scene view. |
| `Unity/Scripts/Kinematics/ROSTransformTreePublisher.cs` | Publishes where the robot and its parts are (`/tf`) and its speed (`/odom`). |
| `Unity/Scripts/Clock/ROSClockPublisher.cs` | Publishes simulation time (`/clock`). |
| `Unity/Scripts/Core/Clock.cs` | The simulation time that the other scripts read. |
| `Unity/Scripts/Core/TimeStamp.cs` | Converts that time to the ROS format. |
| `Unity/Scripts/Core/TransformExtensions.cs` | Converts Unity positions to ROS coordinates. |
| `Unity/Scripts/Core/TransformTreeNode.cs` | Walks the robot's parts so each one can be published. |
| `Unity/Editor/BuildScenarioScene.cs` | Menu **TerrainNav > Choose Map...** picks the map for the next Play; **Build Scenario Scene** recreates the scene (floor, light, camera, robot, loader). |
| `Unity/Editor/PlayScene.cs` | Lets the benchmark press Play without opening a window. |
| `Unity/Scenes/Scenario.unity` | The one scene. |
| `Unity/Prefabs/TurtleBot3ManualConfig.prefab` | The robot, with the drive, lidar, position and clock scripts attached. |
| `Unity/Scripts/TerrainNav.Runtime.asmdef` | Tells Unity which packages our scripts need. |
| `ros2_ws/src/ROS-TCP-Endpoint/` | Third-party bridge between Unity and ROS (a git submodule). Do not edit. |

Which map Unity loads: the `-scenario` command line argument, else the path in `unity_project/Logs/scenario.txt` (written
by **Choose Map...**), else `normal`.

## 4. The driving loop

![The driving loop](images/code_4_driving.png)

1. A goal arrives. `bt_navigator` asks the planner for a route, and asks again every second.
2. It gives the route to the controller, which sends a speed command about 10 times a second.
3. The command goes through the velocity smoother and the collision monitor, then to the simulator as `/cmd_vel`.
4. The simulator moves the robot and publishes new sensor data, and the loop repeats.
5. If it gets stuck, Nav2 clears the costmaps, spins, waits or backs up.

The boxes in grey are Nav2 programs. We configure them but did not write them. The order of the steps is Nav2's
standard behaviour tree. The launch also starts Nav2's path `smoother_server`, which that tree does not call.

| File | What it does |
|---|---|
| `bringup/terrain_nav_bringup/auto_goal.py` | Optional (`auto_goal:=true`). Waits for the lidar and Nav2, then sends the map's `goal` once. With `auto_goal:=repeat` (the demo) it picks a new random goal after every trip, publishes it on `/demo/goal`, and starts a new trip on `/demo/restart`. |
| `bringup/terrain_nav_bringup/adaptive.py` | Optional (`adaptive:=true`). Reads `/scan`; `radius_for()` picks the safety margin and sends it to the local costmap. |
| `team_controllers/team_controllers/node.py` | Optional (`controller:=` one of those below). Reads `/plan`, `/scan`, `/odom`; drives instead of Nav2's controller; publishes `/team_controller/decision` for the demo. |
| `team_controllers/team_controllers/common.py`, `tracker.py` | What they share: route point, the room around the robot; the lidar tracker of moving obstacles, which can also tell two touching movers apart (used by Swerve). |
| `team_controllers/team_controllers/scan_walls.py` | Walls and moving points from the lidar alone (points that arrived where it was empty are moving, the rest are walls); replaces a map. |
| `team_controllers/team_controllers/pure_pursuit.py` | The floor baseline: RPP steering that never slows for anything. |
| `team_controllers/team_controllers/rpp.py`, `vo_ttc.py`, `mppi.py` | Follow the route; dodge; random-sampling search. |
| `team_controllers/team_controllers/stop_wait.py`, `vfh.py`, `apf.py` | Stop for movers; pick a free direction; potential field. |
| `team_controllers/team_controllers/adaptive_swerve.py` | Ours: AdaptiveHybrid's choice of mode with Swerve instead of VO and WAIT. |
| `team_controllers/team_controllers/swerve.py` | Ours: tries 150 paths beside the plan and takes the cheapest smooth one. |
| `team_controllers/team_controllers/adaptive_hybrid.py` | Switches between follow, wait, dodge and unstick. [CONTROLLERS.md](CONTROLLERS.md) explains all. |

## Where the algorithms are applied

The planners and controllers are **not written in this repository**. They are compiled Nav2 libraries installed with
ROS 2 in `/opt/ros/jazzy/lib`, such as `libnav2_navfn_planner.so`. Our code only chooses one and configures it.

For `planner:=Smac2D controller:=RPP`:

| Step | Where | What happens |
|---|---|---|
| 1. You pick | [`bringup.launch.py`](../ros2_ws/src/terrain_nav_bringup/launch/bringup.launch.py), `_setup()` | The names you type are checked |
| 2. Names are translated | [`nav_config.py`](../ros2_ws/src/terrain_nav_bringup/terrain_nav_bringup/nav_config.py), `PLUGINS` | `RPP` becomes its Nav2 entry |
| 3. Settings are loaded | [`nav2_params.yaml`](../ros2_ws/src/terrain_navigation/config/nav2_params.yaml) | Each `plugin:` line names the library to run |
| 4. Your pair is made active | `nav_config.py`, `default_algorithms()` | It is copied into the default slots, `GridBased` and `FollowPath` |
| 5. It runs | Nav2's `planner_server` and `controller_server` | The route is planned every second; speed is computed 10 times a second |

**Not everything that drives is Nav2's.** The controllers in `team_controllers/` are a teammate's methods
([CONTROLLERS.md](CONTROLLERS.md)). Our own is the adaptive safety distance in
[`adaptive.py`](../ros2_ws/src/terrain_nav_bringup/terrain_nav_bringup/adaptive.py). `radius_for()` is the rule, and `on_scan()` sends the result to
the local costmap. It runs only with `adaptive:=true` or `--adaptive`. It changes how much room the controller keeps,
not how the controller or planner calculates.

To change how a path or speed is calculated, you need your own C++ plugin: see
[Your own planner or controller](DEVELOPMENT.md#your-own-planner-or-controller).

### Read the source code

The links open Nav2 version 1.3.13 on GitHub, the version this project was built against. To check yours:
`grep '<version>' /opt/ros/jazzy/share/nav2_navfn_planner/package.xml`

**Planners**

| Name | Idea | Read first | Then |
|---|---|---|---|
| `NavFn` | Spreads a cost outwards over the grid (Dijkstra, or A* as we set it), then walks downhill | [`navfn.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_navfn_planner/src/navfn.cpp): `calcNavFnAstar()`, `calcPath()` | [`navfn_planner.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_navfn_planner/src/navfn_planner.cpp) |
| `Smac2D` | A* over grid cells | [`a_star.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/a_star.cpp): `createPath()` | [`smac_planner_2d.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/smac_planner_2d.cpp), [`node_2d.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/node_2d.cpp) |
| `SmacHybrid` | A* that also tracks heading, so the route has drivable curves | [`a_star.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/a_star.cpp): `createPath()` | [`smac_planner_hybrid.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/smac_planner_hybrid.cpp), [`node_hybrid.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/node_hybrid.cpp) |
| `ThetaStar` | A* that may cut straight across cells it can see past | [`theta_star.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_theta_star_planner/src/theta_star.cpp): `generatePath()`, `losCheck()` | [`theta_star_planner.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_theta_star_planner/src/theta_star_planner.cpp) |

**Controllers**

| Name | Idea | Read first | Then |
|---|---|---|---|
| `DWB` | Tries many speed and turn pairs and scores each with "critics" | [`dwb_local_planner.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp): `coreScoringAlgorithm()`, `scoreTrajectory()` | scoring rules in [`dwb_critics/src/`](https://github.com/ros-navigation/navigation2/tree/1.3.13/nav2_dwb_controller/dwb_critics/src) |
| `RPP` | Steers at a point ahead on the route; slows in curves and near obstacles | [`regulated_pure_pursuit_controller.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp): `computeVelocityCommands()`, `applyConstraints()` | [`collision_checker.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_regulated_pure_pursuit_controller/src/collision_checker.cpp) |
| `MPPI` | Samples thousands of random futures and averages the good ones | [`optimizer.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_mppi_controller/src/optimizer.cpp): `optimize()`, `updateControlSequence()` | scoring rules in [`critics/`](https://github.com/ros-navigation/navigation2/tree/1.3.13/nav2_mppi_controller/src/critics) |
| `Graceful` | A formula that curves smoothly towards a target point | [`smooth_control_law.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_graceful_controller/src/smooth_control_law.cpp): `calculateRegularVelocity()`, `calculateCurvature()` | [`graceful_controller.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_graceful_controller/src/graceful_controller.cpp) |

The safety margin that all of them react to is computed in [`inflation_layer.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_costmap_2d/plugins/inflation_layer.cpp).

To read it in your editor, download it **outside this project**, so that `colcon build` does not compile it:

```bash
git clone -b 1.3.13 --depth 1 https://github.com/ros-navigation/navigation2.git ~/navigation2
```

Editing that copy changes nothing here. To change an algorithm, see
[Your own planner or controller](DEVELOPMENT.md#your-own-planner-or-controller).

## 5. Measuring and checking

![Measuring and checking](images/code_5_measuring.png)

| File | What it does | Uses |
|---|---|---|
| `tools/benchmark.py` | For each planner, controller, map and trial: start a fresh run, send the goal, follow `/odom`, write one CSV row (`--shard 2/4` does one part, so several can run at once). A trip also ends when the robot stands still for 20 s. `Score` adds up path length, smallest gap and collisions. | `sims.py`, `scenario.py`, `nav_config.py` |
| `tools/sims.py` | `Running` starts the launch (and Unity) and stops all of it afterwards. | `bringup.launch.py`, `PlayScene.cs` |
| `tools/run_shards.sh` | Runs `benchmark.py` in N parts at once (own ROS domain and files each, started 15 s apart). | `terrain_nav_bringup/` |
| `tools/power.py` | Prints how many paired trips are needed to find a difference of a given size. | none |
| `tools/test_report.py` | Checks the paired table's counts and p-values (`PYTHONPATH=tools:$PYTHONPATH python3 -m pytest tools/test_report.py`). | `tools/make_report.py` |
| `docs/ANALYSIS_PLAN.md` | What is measured, how the pairs are compared, how many trips, which seeds are for what. | none |
| `docs/STUDY_SETUP.md` | The study's settings in detail: versions, Nav2 and costmap settings, robot, maps, movers, metric definitions, simulator differences. | none |
| `docs/FINAL_REPORT.pdf` | The report of the 21 December 2026 study (Python 272 trips, Unity 60 trips, 160 extra VFH trips). | none |
| `docs/BRIEF_ADAPTIVE_HYBRID.md` | The current task: make AdaptiveHybrid faster (goal, tasks, constraints). | none |
| `docs/MPPI_short.md` | Two-minute speaking script: RPP against MPPI, and why MPPI gets the robot unstuck. | none |
| `docs/MPPI.md` | How the unstuck MPPI works, why it freezes at a narrow doorway, what to try and how to test it. | none |
| `tools/export_study_data.py` | Copies the small part of a study's results (trips, seeds, driven paths) into `data/<study>/`, which is in git. | `results/`, `data/final_study/` |
| `data/final_study/` | Trips, drawn seeds and driven paths of the final study (`python`, `unity` and the extra `vfh` test). | none |
| `tools/check_against_teammate.py` | Runs the teammate's code (in `others/`) and `team_controllers/` on the same situations and compares. | `others/` |
| `tools/plan_routes.py` | Asks all four planners for a route on each map without driving, and takes a picture of each map in Unity. | `sims.py`, `scenario.py` |
| `tools/make_report.py` | Turns a study folder (`runs*.csv`, `paths/`, ...) into charts, tables, the shortlist and `report.pdf`. | a study folder |
| `tools/report.py` | Turns CSV files into Markdown tables. | the CSV files |
| `tools/check_parity.py` | Sends the same drive commands to both simulators, without Nav2, and compares lidar and path. | `sims.py` |
| `tools/demo.sh` | Starts the demo: AdaptiveHybrid (or another controller) + NavFn on `demo_6`, `demo_10` or `demo_dense`, endless trips, Unity (or RViz). | `bringup.launch.py` |
| `tools/run_tests.sh` | Builds, then runs the ROS tests and the Unity tests. | the tests |
| `tools/draw_code_maps.py` | Draws the diagrams of this page and of `CONTROLLERS.md`. Edit it when the code changes. | |
| `bringup/test/test_scenario.py` | Lidar, clearance, movers, and that every map's goal is reachable. | `scenario.py` |
| `bringup/test/test_nav_config.py` | Settings reach the chosen algorithm; typos are refused. | `nav_config.py` |
| `ros2_ws/src/python_sim/test/test_sim.py` | RViz gets every obstacle and the goal. | `sim.py` |
| `bringup/test/test_auto_goal.py` | The goal is taken from the map file; a random goal is free and far from the last. | `auto_goal.py` |
| `bringup/test/test_adaptive.py` | The safety margin rule. | `adaptive.py` |
| `team_controllers/test/test_controllers.py` | The mode choice (dodge, wait, narrow places), the robot radius against movers, the tracker, the pose at scan time, that Swerve passes an oncoming mover without stopping, that it does not change sides when Nav2's plan does, that Swerve steps aside for a mover that comes over the goal, that Swerve gets through the doorway where it once stood still, that AdaptiveSwerve dodges where AdaptiveHybrid waits, that the tracker can tell two touching movers apart, and that each controller heads for the goal. | `team_controllers/` |
| `team_controllers/test/test_scan_walls.py` | A wall stays fixed, also when a mover hid it; a circle that crosses, drives away or passes a wall is found moving. | `team_controllers/` |
| `team_controllers/test/test_mppi_doorway.py` | MPPI alone drives through a 0.80 m doorway (true map, no movers) without touching a wall. | `team_controllers/` |
| `Unity/Tests/EditMode/CoreTests.cs` | Time and coordinate conversion, and that Unity can read every map file. | |
| `Unity/Tests/EditMode/TerrainNav.Tests.asmdef` | Setup for the Unity tests. | |

## Other files

| File | What it is |
|---|---|
| `bringup/scenarios/*.json` | The maps: `thin`, `normal`, `dense`, `wall`, `pole`, `gap`, `cluster`, `moving`, `course`, the demo maps `demo_6` and `demo_10` (movers only) and `demo_dense` (20 posts, 7 movers), and the 8 levels `arena_p1_open` to `arena_p8_gauntlet` |
| `bringup/rviz/nav.rviz` | What RViz shows |
| `bringup/setup.py` | Which files get installed, and the commands `adaptive` and `auto_goal` |
| `bringup/setup.cfg`, `package.xml`, `resource/` | Standard ROS package files; the same in `terrain_navigation/`, `python_sim/` and `team_controllers/` |
| `bringup/terrain_nav_bringup/__init__.py` | Empty; makes the folder a Python package |
| `ros2_ws/src/terrain_navigation/setup.py` | Installs `nav2_params.yaml` |
| `unity_project/Packages/manifest.json` | The Unity packages used |
| `Unity/Settings/`, `DefaultVolumeProfile.asset`, `UniversalRenderPipelineGlobalSettings.asset` | Unity graphics settings |
| `Unity/turtlebot3/`, `Materials/`, `Resources/` | Robot model, colours and the ROS connection settings |
| `README.md`, `docs/` | Setup, team tasks, these guides, credits; pictures in `docs/images/` |
| `CLAUDE.md` | Rules for the AI assistant |
| `.gitignore`, `.gitmodules` | What git skips; where the bridge comes from |

`ros2_ws/build`, `install`, `log`, `results` and `unity_project/Library`, `Logs` are generated. Never edit them.

## Where to look

| I want to change | Open |
|---|---|
| a map | `bringup/scenarios/` |
| a speed or tolerance for everyone | `bringup/config/nav.yaml` |
| one algorithm's setting | `nav2_params.yaml` |
| what starts with a run | `bringup.launch.py` |
| robot size or lidar | `scenario.py` **and** the Unity prefab, then run `check_parity.py` |
| how a run is scored | `benchmark.py` |
| what the results table shows | `report.py` |
