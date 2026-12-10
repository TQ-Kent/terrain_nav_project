# How the system works

One robot has to get from a start to a goal without hitting anything. We swap the algorithms that do this and measure
the difference. To install and run it, see the [README](../README.md).

## The whole system

```mermaid
flowchart TD
    S[/"Scenario file<br>scenarios/*.json"/]

    subgraph SIM["Simulator (pick one)"]
        PY["Python<br>sim.py"]
        UN["Unity<br>Scenario.unity"]
    end

    S -- obstacles --> PY
    S -- obstacles --> UN
    S -- "static obstacles" --> MAP["Map server<br>(map of the walls)"]

    PY & UN -- "/scan (lidar)" --> COST
    PY & UN -- "/odom, /tf (where am I)" --> COST
    MAP -- /map --> COST

    subgraph NAV["Nav2"]
        GOAL["BT navigator<br>takes the goal, replans, recovers"]
        COST["Costmaps<br>which places are safe"]
        PLAN["PLANNER<br>route to the goal<br>NavFn / Smac2D / SmacHybrid / ThetaStar"]
        CTRL["CONTROLLER<br>speed and turn right now<br>DWB / RPP / MPPI / Graceful"]
        SMOOTH["Velocity smoother<br>limits acceleration"]
        SAFE["Collision monitor<br>slows down before a hit"]
    end

    USER(["Goal: RViz click or benchmark.py"]) --> GOAL
    GOAL --> PLAN
    COST --> PLAN
    PLAN -- "path (/plan)" --> CTRL
    COST --> CTRL
    CTRL -- /cmd_vel_nav --> SMOOTH
    SMOOTH -- /cmd_vel_smoothed --> SAFE
    SAFE -- /cmd_vel --> SIM
```

In words:

1. The **scenario file** says where the obstacles and the goal are.
2. A **simulator** builds that world, moves the robot and produces lidar and position data.
3. The **costmaps** turn the map and the lidar into "safe" and "unsafe" places.
4. The **planner** finds a route on the costmap.
5. The **controller** follows the route, about 10 times a second, steering around anything new.
6. The speed command is smoothed, safety-checked and sent back to the robot.

**Planner and controller:** the planner decides *where to go*, the controller decides *how to move*. A good route can
still fail if the controller cuts a corner, which is what this project studies.

## The benchmark

```mermaid
flowchart LR
    A["benchmark.py<br>next planner + controller<br>+ scenario"] --> B["Start simulator<br>and Nav2"]
    B --> C["Ask for a path<br>(times the planner)"]
    C --> D["Send the goal"]
    D --> E["Watch the true position:<br>time, distance, closest gap,<br>collisions, recoveries"]
    E --> F[("results/runs.csv<br>one row per run")]
    F --> A
    F --> G["report.py<br>tables"]
```

Every run starts fresh, so one run cannot affect the next. A run that could not start (for example Unity did not open)
writes no row, so setup problems are never counted against an algorithm.

## The files

All Python paths are under `ros2_ws/src/terrain_nav_bringup/`.

| File | Job |
|---|---|
| `scenarios/*.json` | The maps |
| `terrain_nav_bringup/scenario.py` | Geometry on a map: what the lidar sees, how close the robot is, the map image |
| `terrain_nav_bringup/sim.py` | The Python simulator |
| `terrain_nav_bringup/nav_config.py` | Combines the two settings files for one run |
| `launch/bringup.launch.py` | Starts the simulator, Nav2 and RViz |
| `config/nav.yaml` | Settings shared by all algorithms (speed, robot size, goal tolerance) |
| `test/` | Tests |

| File | Job |
|---|---|
| `ros2_ws/src/terrain_navigation/config/nav2_params.yaml` | Settings of each planner and controller |
| `tools/benchmark.py` | Runs and scores |
| `tools/report.py` | Tables from the results |
| `tools/sims.py` | Starts and stops a simulator for the two tools that need one |
| `tools/check_parity.py` | Checks that Python and Unity behave alike |
| `tools/run_tests.sh` | All tests |

Unity, under `unity_project/Assets/`:

| File | Job |
|---|---|
| `Scripts/Scenario/ScenarioLoader.cs` | Builds the obstacles of a scenario file when you press Play |
| `Scripts/Kinematics/AGVController.cs` | Turns `/cmd_vel` into wheel speeds |
| `Scripts/Kinematics/ROSTransformTreePublisher.cs` | Sends the robot's position (`/tf`, `/odom`) |
| `Scripts/Sensors/LaserScanSensor.cs` | The lidar (`/scan`) |
| `Scripts/Clock/ROSClockPublisher.cs` | Sends simulation time (`/clock`) |
| `Scripts/Core/` | Small helpers for time and coordinates |
| `Editor/BuildScenarioScene.cs` | Menu **TerrainNav > Build Scenario Scene** |
| `Editor/PlayScene.cs` | Lets the benchmark start Unity without a window |

`ros2_ws/src/ROS-TCP-Endpoint` is a third-party bridge between Unity and ROS. We do not edit it.

## What the parts say to each other

| Topic | Contents | From → to |
|---|---|---|
| `/clock` | simulation time | simulator → everything |
| `/scan` | 360 lidar distances | simulator → costmaps, collision monitor |
| `/odom`, `/tf` | robot position and speed | simulator → Nav2, benchmark |
| `/map` | walls and fixed obstacles | map server → global costmap |
| `/plan` | the planner's route | planner → RViz |
| `/cmd_vel` | drive command | collision monitor → simulator |
| `/navigate_to_pose` (action) | "drive to this point" | benchmark → BT navigator |

Coordinates are ROS ones: x forward, y left, the robot starts at (0, 0). In Unity that is x = -y and z = x.

## How a planner and controller are chosen

`nav2_params.yaml` holds the settings of all eight algorithms. At launch, `nav_config.py` copies your two choices into
the slots Nav2 uses by default (`GridBased` for the planner, `FollowPath` for the controller). Nothing else changes
between runs, so any difference in the results comes from the algorithms.

## How Python and Unity stay alike

Both read the same scenario file and publish the same topics. The lidar, robot size and speed limits are copied from the
Unity robot; the Python acceleration and turning were tuned to match it. If you change the robot or the lidar, change
both and run `python3 tools/check_parity.py`.

## How to change things

| I want to | Do this |
|---|---|
| Add a map | Copy a file in `scenarios/`, edit it, `colcon build` |
| Change a shared setting once | `ros2 launch ... set:=speed.max_linear=0.8` |
| Tune one algorithm once | `ros2 launch ... set:=algorithm.RPP.lookahead_dist=0.4` |
| Change a setting for good | Edit `config/nav.yaml` (shared) or `nav2_params.yaml` (one algorithm) |
| Add another Nav2 algorithm | Add its block to `nav2_params.yaml`, list it under `planner_plugins` or `controller_plugins`, add its name to `PLUGINS` in `nav_config.py` and to the lists at the top of `tools/benchmark.py` |

### Where our own ideas would go

Neither is built yet. These are starting points.

- **Adaptive safety distance:** a new ROS node that reads `/scan` and the speed from `/odom`, decides how much room is
  needed, and changes the costmaps' `inflation_radius` while driving (Nav2 lets you set it as a parameter at run time).
- **Switching algorithms:** a new ROS node that judges how crowded `/scan` is and publishes the controller or planner
  to use on `/controller_selector` or `/planner_selector`, which Nav2's default behavior tree listens to. RPP, MPPI,
  Graceful, Smac2D, SmacHybrid and ThetaStar can be picked by name at any time. DWB and NavFn sit in the default slots,
  which the launch overwrites with your chosen pair, so launch with `controller:=DWB planner:=NavFn` if the node needs
  them (they are then picked as `FollowPath` and `GridBased`).

Write the node in `terrain_nav_bringup/`, add it to `bringup.launch.py` behind an on/off argument, and compare runs
with it on and off.
