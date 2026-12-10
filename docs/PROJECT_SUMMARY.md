# Project summary

Three TurtleBot3 robots inspect a simulated power plant: they divide the tasks among themselves, drive to them and
avoid each other and walking workers.

## Technology

| Layer | What is used |
|---|---|
| Simulation | Unity 6000.0.84f1 with URP, ArticulationBody physics, NavMesh for the workers |
| Robot middleware | ROS 2 Jazzy, linked to Unity by ROS-TCP-Endpoint |
| Navigation | Nav2, one trimmed stack per robot |
| Sensing | Simulated 2D lidar (360 beams, 10 m range) |
| Position and map | True pose from Unity and a map generated from the scene (no SLAM) |
| Code | C# for Unity, Python for ROS nodes and tools |
| Testing | colcon tests, Unity EditMode tests, 3-robot end-to-end script |

## ROS 2 side

### Run it with RViz

```bash
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch terrain_multirobot bringup_multirobot.launch.py profile:=reliable   # then press Play in Unity
```

RViz opens with the map, each robot's lidar scan, planned path and footprint, and the task markers. Local costmaps are
in the list but switched off. The "2D Goal Pose" tool sends a goal to robot0. Add `rviz:=false` to run without RViz.

Commands typed in another terminal need the launch's network settings:

```bash
export ROS_DOMAIN_ID=44 ROS_LOCALHOST_ONLY=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ros2 node list
ros2 topic hz /robot0/scan
ros2 topic echo /cbba/done
```

Other launch arguments: `robots`, `tasks`, `map`, `bundle` (tasks per robot, default tasks divided by robots, rounded up), `planner`, `controller`,
`lean` and `set` (override any value in `nav.yaml`).

### Packages

| Package | Contents |
|---|---|
| `terrain_multirobot` | Launch file, CBBA agent, task publisher, TF relay, tasks, map, RViz layout |
| `terrain_multirobot_msgs` | `TaskPoint`, `TaskList`, `CbbaMsg`, `TaskDone` messages |
| `terrain_navigation` | Nav2 parameters |
| `terrain_nav_bringup` | `nav.yaml` settings and Nav2 parameter generation |
| `ROS-TCP-Endpoint` | Bridge to Unity (submodule) |

### Nodes

| Node | Count | Job |
|---|---|---|
| `ros_tcp_endpoint` | 1 | Connects Unity to ROS on port 10000 |
| `map_server` and its lifecycle manager | 1 | Publishes the plant yard map |
| `static_transform_publisher` | 1 | Fixed `map` to `odom` transform |
| `task_publisher` | 1 | Publishes the tasks and their progress |
| `tf_relay` | per robot | Copies TF into the robot's namespace and publishes the other robots as obstacles |
| `cbba_agent` | per robot | Bids on tasks, then sends them to Nav2 one by one |
| Nav2: planner, controller, smoother, behaviors, BT navigator, velocity smoother, collision monitor, lifecycle manager | per robot | Navigation |
| `rviz2` | 1 | Visualisation |

### Topics, actions and frames

| Name | Type | Direction |
|---|---|---|
| `/clock`, `/tf` | clock, transforms | Unity to ROS |
| `/robotK/scan`, `/robotK/odom` | `LaserScan`, `Odometry` | Unity to ROS |
| `/robotK/cmd_vel` | `Twist` | Nav2 to Unity |
| `/robotK/cmd_vel_nav`, `/robotK/cmd_vel_smoothed` | `Twist` | inside Nav2, before the safety check |
| `/robotK/plan` | `Path` | planner output |
| `/robotK/peers` | `PointCloud2` | TF relay to costmaps and collision monitor |
| `/map` | `OccupancyGrid` | map server |
| `/cbba/tasks`, `/cbba/messages`, `/cbba/done` | project messages | task allocation |
| `/cbba/task_markers`, `/cbba/task_viz` | `String` (JSON), `MarkerArray` | task display in Unity and RViz |
| `/robotK/navigate_to_pose` | action | CBBA agent to Nav2 |

Frames: `map` -> `odom` -> `robotK/base_footprint` -> `robotK/base_link` -> sensors. All robots share `map` and `odom`.

## Algorithms

- **Task allocation: CBBA** (Consensus-Based Bundle Algorithm, Choi, Brunet and How 2009). Each robot bids on tasks
  and the robots resolve conflicts by exchanging messages, 2 times a second, with no central controller. A task's
  value shrinks the later a robot would arrive.
- **Route planning: Smac2D**, a cost-aware A* search on the map grid.
- **Path following: Regulated Pure Pursuit (RPP)**, which steers toward a point ahead on the path and slows near
  obstacles.
- **Safety: Nav2 Collision Monitor**, which cuts the speed when a collision is close. Each robot also receives the
  others' outlines, because the lidar passes over them.

Main settings (`reliable` profile in `ros2_ws/src/terrain_nav_bringup/config/nav.yaml`): top speed 0.8 m/s,
look-ahead 0.35 m, robot radius 0.17 m, obstacle margin 0.5 m. Recovery starts after 2 s without progress.

## Timeline

1. **Single robot in a maze:** SLAM, exploration, and a comparison of planners and controllers.
2. **Reliability:** stall analysis, the `reliable` profile and a speed governor (since removed).
3. **Multi-robot:** CBBA, per-robot Nav2, automated Unity tests.
4. **Refinement:**
   - Speed fixes: robots publish odometry, see each other as obstacles, and start without fixed delays.
   - New plant yard map for 3 robots, with the Nav2 map generated from the scene.
   - Removal of the maze system, the speed governor and old documents.
   - New lighting, robot colours and labels, clipping fixes and a follow camera.

## Benchmarks

**Metrics:** goal or task success, completion time, path length, planning time, startup time, time moving or held by
the Collision Monitor, moving speed and simulation speed.

These samples are small. The maze results come from earlier project records and do not carry over directly to the
plant yard. The raw data and old documents are in git history, before commit `123e0c8`.

### 1. Choosing the algorithms

16 planner and controller pairs, 2 trials each, in a simplified simulator without Unity.

| Controller | Goals reached | Mean time | Mean path |
|---|---|---|---|
| **RPP** | **8/8** | **48.6 s** | **34.0 m** |
| Graceful | 6/8 | 66.6 s | 37.1 m |
| MPPI | 6/8 | 79.0 s | 35.3 m |
| DWB | 4/8 | 50.1 s | 35.1 m |

Times and paths are means of the successful trials only. Smac2D + RPP was the best pair (42.2 s, 32.7 m).

### 2. Tuning in Unity

At 0.8 m/s the `reliable` profile reached the goal in 5 of 5 runs (median 47.0 s). Shortening the look-ahead from
0.6 to 0.35 m stopped the robot getting stuck at a narrow gap.

### 3. What was slow

Planning was not the cause: a median of about 21 ms in the first test and 4-6 ms in recent runs. The losses came from
startup, robots pushing each other, and recoveries.

| 3 robots in the maze | Before | After |
|---|---|---|
| Time to first goal | 41 s | 9 s |
| Robots pushing each other | about 35 s each | 11 s or less |

After these fixes, three runs completed 8, 9 and 10 of 10 tasks.

### 4. Plant yard

3 robots, 4 tasks unless noted, times include startup.

| Stage | Result |
|---|---|
| First version | 3 of 3 runs completed all tasks, 64-83 s |
| After removing the maze code | 57-61 s |
| With new graphics | all tasks, 89 s and 69 s (one run each) |
| 10 tasks (2026-12-07) | 2 of 2 runs completed all tasks, 82 and 86 s |

## Still open

- **Speed:** robots average about 0.4-0.5 m/s while moving, against a 0.8 m/s limit. Not tuned yet.
- **Task scoring:** uses straight-line distance, ignoring walls.
- **Planned work:** a customer dashboard, camera perception for AI, and removing unused planner settings.
