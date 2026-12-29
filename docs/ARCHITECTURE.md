# How the system works

One robot has to get from a start to a goal without hitting anything. We swap the algorithms that do this and measure
the difference. To install and run it, see the [README](../README.md).

## The whole system

![How the system works: map file, simulator, costmap, planner, controller, safety check, and back to the simulator](images/system_flow.png)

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

![The benchmark: pick, start, drive, measure, save, repeat](images/benchmark_flow.png)

Every run starts fresh, so one run cannot affect the next. A run that could not start (for example Unity did not open)
writes no row, so setup problems are never counted against an algorithm.

## The files

Every file, what it does and how they connect, with diagrams: [CODE_GUIDE.md](CODE_GUIDE.md).

## What the parts say to each other

| Topic | Contents | From → to |
|---|---|---|
| `/clock` | simulation time | simulator → everything |
| `/scan` | 360 lidar distances | simulator → costmaps, collision monitor |
| `/odom`, `/tf` | robot position and speed | simulator → Nav2, benchmark |
| `/map` | walls and fixed obstacles | map server → global costmap |
| `/plan` | the planner's route | planner → RViz |
| `/team_controller/decision` | the controller's mode, why, command, the movers it tracks and which one caused the mode (JSON text, 10 Hz) | `team_controllers/node.py` → Unity's `DecisionView` and `DemoHud` |
| `/demo/goal`, `/demo/restart` | the current random goal; "start a new trip" (demo only) | `auto_goal.py` → Unity; Unity's Restart button → `auto_goal.py` |
| `/cmd_vel` | drive command | collision monitor → simulator |
| `/navigate_to_pose` (action) | "drive to this point" | benchmark → BT navigator |

Coordinates are ROS ones: x forward, y left, the robot starts at (0, 0). In Unity that is x = -y and z = x.

## How a planner and controller are chosen

`nav2_params.yaml` holds the settings of all eight algorithms. At launch, `nav_config.py` copies your two choices into
the slots Nav2 uses by default (`GridBased` for the planner, `FollowPath` for the controller). Nothing else changes
between runs, so any difference in the results comes from the algorithms.

With `controller:=AdaptiveHybrid`, `VO_TTC`, `StopWait`, `VFH` or `APF` (a teammate's) or `Swerve` or `AdaptiveSwerve` (ours), our own node drives instead: the node
in `team_controllers/` reads `/plan`, `/scan` and `/odom` (no map, no simulator position) and sends the commands, and the Nav2 controller's are ignored
([CONTROLLERS.md](CONTROLLERS.md)).

## How Python and Unity stay alike

Both read the same scenario file and publish the same topics. The lidar, robot size and speed limits are copied from the
Unity robot; the Python acceleration and turning were tuned to match it. If you change the robot or the lidar, change
both and run `python3 tools/check_parity.py`.

## How to change things

To tune settings, add a map, node or algorithm, and compare the result, see the [development guide](DEVELOPMENT.md).
