# What we built and what comes from others

Status: 14 December 2026, branch `baseline/pathfinding`.

**In short:** the navigation algorithms, the robot model and the simulation engine are other people's work. This project
built the test setup around them (maps, a second simulator, the benchmark) and one small rule of its own.

## Others' work, used as it is

| What | By | Used for |
|---|---|---|
| ROS 2 Jazzy | Open Robotics and contributors | Communication between the programs |
| [Nav2](https://github.com/ros-navigation/navigation2) (Apache-2.0) | Nav2 contributors | **All 4 planners and all 4 controllers**, costmaps, behaviour tree, safety monitor |
| Unity 6 and its packages | Unity Technologies | 3D simulator and physics |
| ROS-TCP-Endpoint, ROS-TCP-Connector, URDF-Importer | Unity Technologies | Unity–ROS connection, loading the robot |
| TurtleBot3 model (Apache-2.0) | ROBOTIS | The robot's shape, in `unity_project/Assets/turtlebot3/` |
| NumPy, SciPy, Pillow | Their authors | Geometry, map handling, diagrams |

## Others' code, adapted for this project

Unity scripts that started from Unity's
[Robotics-Nav2-SLAM-Example](https://github.com/Unity-Technologies/Robotics-Nav2-SLAM-Example), about 600 lines in
`unity_project/Assets/Scripts/`:

| Scripts | How we know |
|---|---|
| `Core/Clock.cs`, `Core/TimeStamp.cs` | The file says it was ported from that example |
| `Sensors/LaserScanSensor.cs`, `Kinematics/ROSTransformTreePublisher.cs` | The file says it was ported from an "original" |
| `Core/TransformExtensions.cs`, `Core/TransformTreeNode.cs`, `Clock/ROSClockPublisher.cs`, `Kinematics/AGVController.cs` | Same kind of code as in the example; **still to be compared with it** |

`nav2_params.yaml` holds our values for Nav2's settings; the setting names and layout are Nav2's.

## Built in this project

About 1,600 lines of code and tests.

| Part | Files | What is ours |
|---|---|---|
| Test maps | `scenarios/*.json` | 9 main maps (the 8 arena maps are covered below) |
| Map handling | `scenario.py` | One file drives both simulators, including obstacles hidden from the planner |
| Python simulator | `ros2_ws/src/python_sim/` | A light robot and lidar simulator |
| Launch and shared settings | `bringup.launch.py`, `nav_config.py`, `config/nav.yaml` | Switching algorithms with equal settings |
| Own behaviour | `adaptive.py`, `auto_goal.py` | Adaptive safety distance; sending the map's goal |
| Benchmark | `tools/benchmark.py`, `report.py`, `sims.py`, `check_parity.py` | Repeatable runs, scoring, comparing the simulators |
| Unity side | `ScenarioLoader.cs`, the two `Editor/` scripts | Building a map on Play, map chooser, benchmark hookup |
| Tests and documents | `test/`, `Tests/EditMode/`, `docs/` | |

**We did not write any planner, and the four compared Nav2 controllers are not ours.** The code in `team_controllers/` is a
teammate's controller, ported to a ROS node: the decisions and behaviours are theirs, the ROS connection is ours. The
one rule of our own, the adaptive safety distance, only changes a Nav2 setting, and it has not yet been shown to help.

## Material from teammates

| What | How it is used |
|---|---|
| Algorithm testing report (400 runs in their own Python simulator) | The 8 arena maps were rebuilt from its figure. Its results are theirs, not Nav2 results |
| AdaptiveHybrid, VO/TTC, StopWait, VFH+, APF code (their Python simulator) | Ported into `team_controllers/`; ask them before publishing it |
| CBBA report, questionnaires | Background; not part of the current code |

## Help from AI

Much of the code and documentation was written with Claude Code, an AI coding assistant: 38 of the 40 commits on this
branch carry its co-author line. The team chose the direction, and every member should be able to explain the parts they
present.
