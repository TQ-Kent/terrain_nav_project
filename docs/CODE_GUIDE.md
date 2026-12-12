# Code guide: every file and how they connect

Five diagrams, each followed by the files in it. For the short overview see [ARCHITECTURE.md](ARCHITECTURE.md); to
change the code see [DEVELOPMENT.md](DEVELOPMENT.md).

Short names used below: **bringup** = `ros2_ws/src/terrain_nav_bringup/`, **Unity** = `unity_project/Assets/`.

Contents: [Folders](#1-folders) · [Starting a run](#2-starting-a-run) · [Simulators](#3-the-two-simulators) ·
[Driving](#4-the-driving-loop) · [Measuring](#5-measuring-and-checking) · [Other files](#other-files) ·
[Where to look](#where-to-look)

## 1. Folders

![The folders and how they connect](code_1_folders.png)

Only three things hold our own logic: `terrain_nav_bringup/` (Python), `unity_project/` (C#) and `tools/` (Python).
`terrain_navigation/` is a settings file. Nav2 and the Unity bridge are other people's code.

## 2. Starting a run

![What happens when a run starts](code_2_startup.png)

| File | What it does | Uses | Used by |
|---|---|---|---|
| `bringup/launch/bringup.launch.py` | Reads the arguments (`scenario`, `sim`, `planner`, `controller`, `rviz`, `nav`, `adaptive`, `set`) and starts the simulator, map server, Nav2 servers and RViz. Uses ROS domain 44, this computer only. `SERVERS` lists the Nav2 programs. | `nav_config.py`, `scenario.py`, both settings files | you, `sims.py` |
| `bringup/terrain_nav_bringup/nav_config.py` | `merged()` applies `set:=` to `nav.yaml`. `nav2_params()` writes a temporary settings file, giving every controller the same speeds and tolerances. `default_algorithms()` puts your planner and controller in Nav2's default slots. `PLUGINS` maps the names you type to Nav2's. | `nav.yaml`, `nav2_params.yaml` | launch, `benchmark.py` |
| `bringup/config/nav.yaml` | Settings shared by all algorithms: speed, robot size, safety margin, goal tolerance. | | `nav_config.py` |
| `ros2_ws/src/terrain_navigation/config/nav2_params.yaml` | Every Nav2 setting: 4 planners, 4 controllers, both costmaps, recoveries, smoother, safety check. Speeds here are replaced at launch. | | `nav_config.py` |

**The point to remember:** the two settings files are never used directly. Each run gets a fresh temporary copy that
combines them.

## 3. The two simulators

![The Python and Unity simulators](code_3_simulators.png)

Either one answers the same question: given a drive command, where is the robot now and what does its lidar see? Nav2
cannot tell which one it is talking to.

### Python

| File | What it does |
|---|---|
| `bringup/terrain_nav_bringup/scenario.py` | All the geometry. `load()` reads a map file; `raycast()` computes the lidar; `clearance()` gives the gap between robot and obstacles; `mover_position()` moves obstacles; `write_map()` makes the Nav2 map (fixed obstacles only). The robot's size and lidar are constants at the top. |
| `bringup/terrain_nav_bringup/sim.py` | The simulator node. `on_cmd()` receives `/cmd_vel`; `step()` moves the robot and stops it at obstacles; `publish()` sends `/clock` (50 Hz), `/odom` and `/tf` (20 Hz), `/scan` (10 Hz). |

### Unity

| File | What it does |
|---|---|
| `Unity/Scripts/Scenario/ScenarioLoader.cs` | On Play, reads the same map file and builds boxes, poles, moving obstacles and the goal marker; frames the camera. ROS (x, y) is Unity (z = x, x = -y). |
| `Unity/Scripts/Kinematics/AGVController.cs` | Turns `/cmd_vel` into left and right wheel speeds. Stops after 0.5 s without a command. |
| `Unity/Scripts/Sensors/LaserScanSensor.cs` | The lidar: casts 360 rays and publishes `/scan`. |
| `Unity/Scripts/Kinematics/ROSTransformTreePublisher.cs` | Publishes where the robot and its parts are (`/tf`) and its speed (`/odom`). |
| `Unity/Scripts/Clock/ROSClockPublisher.cs` | Publishes simulation time (`/clock`). |
| `Unity/Scripts/Core/Clock.cs` | The simulation time that the other scripts read. |
| `Unity/Scripts/Core/TimeStamp.cs` | Converts that time to the ROS format. |
| `Unity/Scripts/Core/TransformExtensions.cs` | Converts Unity positions to ROS coordinates. |
| `Unity/Scripts/Core/TransformTreeNode.cs` | Walks the robot's parts so each one can be published. |
| `Unity/Editor/BuildScenarioScene.cs` | Menu **TerrainNav > Build Scenario Scene**: recreates the scene (floor, light, camera, robot, loader). |
| `Unity/Editor/PlayScene.cs` | Lets the benchmark press Play without opening a window. |
| `Unity/Scenes/Scenario.unity` | The one scene. |
| `Unity/Prefabs/TurtleBot3ManualConfig.prefab` | The robot, with the drive, lidar, position and clock scripts attached. |
| `Unity/Scripts/TerrainNav.Runtime.asmdef` | Tells Unity which packages our scripts need. |
| `ros2_ws/src/ROS-TCP-Endpoint/` | Third-party bridge between Unity and ROS (a git submodule). Do not edit. |

Which map Unity loads: the `-scenario` command line argument, else the path written in `unity_project/Logs/scenario.txt`,
else `normal`.

## 4. The driving loop

![The driving loop](code_4_driving.png)

1. A goal arrives. `bt_navigator` asks the planner for a route, and asks again every second.
2. It gives the route to the controller, which sends a speed command about 10 times a second.
3. The command goes through the velocity smoother and the collision monitor, then to the simulator as `/cmd_vel`.
4. The simulator moves the robot and publishes new sensor data, and the loop repeats.
5. If it gets stuck, Nav2 clears the costmaps, spins, waits or backs up.

The boxes in grey are Nav2 programs. We configure them but did not write them. The order of the steps is Nav2's
standard behaviour tree. The launch also starts Nav2's path `smoother_server`, which that tree does not call.

| File | What it does |
|---|---|
| `bringup/terrain_nav_bringup/adaptive.py` | Optional (`adaptive:=true`). Reads `/scan`; `radius_for()` picks the safety margin and sends it to the local costmap. |

## 5. Measuring and checking

![Measuring and checking](code_5_measuring.png)

| File | What it does | Uses |
|---|---|---|
| `tools/benchmark.py` | For each planner, controller, map and trial: start a fresh run, send the goal, follow `/odom`, write one CSV row. `Score` adds up path length, smallest gap and collisions. | `sims.py`, `scenario.py`, `nav_config.py` |
| `tools/sims.py` | `Running` starts the launch (and Unity) and stops all of it afterwards. | `bringup.launch.py`, `PlayScene.cs` |
| `tools/report.py` | Turns CSV files into Markdown tables. | the CSV files |
| `tools/check_parity.py` | Sends the same drive commands to both simulators, without Nav2, and compares lidar and path. | `sims.py` |
| `tools/run_tests.sh` | Builds, then runs the ROS tests and the Unity tests. | the tests |
| `tools/draw_code_maps.py` | Draws the five diagrams on this page. Edit it when the code changes. | |
| `bringup/test/test_scenario.py` | Lidar, clearance, movers, and that every map's goal is reachable. | `scenario.py` |
| `bringup/test/test_nav_config.py` | Settings reach the chosen algorithm; typos are refused. | `nav_config.py` |
| `bringup/test/test_adaptive.py` | The safety margin rule. | `adaptive.py` |
| `Unity/Tests/EditMode/CoreTests.cs` | Time and coordinate conversion, and that Unity can read every map file. | |
| `Unity/Tests/EditMode/TerrainNav.Tests.asmdef` | Setup for the Unity tests. | |

## Other files

| File | What it is |
|---|---|
| `bringup/scenarios/*.json` | The maps: `thin`, `normal`, `dense`, `wall`, `pole`, `gap`, `cluster`, `moving`, `course` |
| `bringup/rviz/nav.rviz` | What RViz shows |
| `bringup/setup.py` | Which files get installed, and the commands `sim` and `adaptive` |
| `bringup/setup.cfg`, `package.xml`, `resource/` | Standard ROS package files; the same in `terrain_navigation/` |
| `bringup/terrain_nav_bringup/__init__.py` | Empty; makes the folder a Python package |
| `ros2_ws/src/terrain_navigation/setup.py` | Installs `nav2_params.yaml` |
| `unity_project/Packages/manifest.json` | The Unity packages used |
| `Unity/Settings/`, `DefaultVolumeProfile.asset`, `UniversalRenderPipelineGlobalSettings.asset` | Unity graphics settings |
| `Unity/turtlebot3/`, `Materials/`, `Prefabs/Marker.prefab`, `Resources/` | Robot model, colours and the ROS connection settings |
| `README.md`, `docs/` | Setup, team tasks, these guides, credits |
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
