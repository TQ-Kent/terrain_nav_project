# Multi-robot inspection of the plant yard

Reference allocation implementation vendored in `terrain_multirobot/cbba/` (`simulate()` is the oracle in the tests).

## Camera
In the Game view: keys 1-3 follow one robot, 0 shows the overview, T resumes the automatic tour.

## How it fits together

- Unity publishes one global `/tf`. With a `RobotNamespace` component on a robot, its topics are `/robotK/scan`, `/robotK/cmd_vel` and its frames `robotK/base_link`, ... `map` and `odom` stay shared (`map` -> `odom` identity, `odom` = Unity world origin), so a robot's pose in `map` is its true pose.
- Nav2's `navigation_launch.py` reads `/robotK/tf`, so `tf_relay` copies the global TF there. The launch pushes the namespace itself (that file does not).
- The site map is known (`maps/plant_yard.yaml`, written by the scene builder); no SLAM. Task points are in the map frame (robot0's start; x north, y west).
- Each `cbba_agent` loops at 2 Hz: read the other robots' `/cbba/messages`, resolve conflicts, bid, broadcast. When its state is unchanged for 6 steps and it has heard every robot, it sends its path to its own Nav2 task by task. Scoring uses straight-line distance (a wall makes this wrong; path-length scoring is next).
- `tf_relay` also publishes the other robots' outlines (`/robotK/peers`) into each costmap and collision monitor: the lidar passes over a robot body.
- Walking workers have colliders (lidar sees them) and avoid the robots.

## Run

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash     # after colcon build
python3 tools/test_multirobot.py --editor                                 # Unity editor open
```
Or press Play in `Assets/Scenes/PlantYard.unity` and `ros2 launch terrain_multirobot bringup_multirobot.launch.py profile:=reliable`.
The launch uses ROS domain 44: other ROS commands need `export ROS_DOMAIN_ID=44 ROS_LOCALHOST_ONLY=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`.
Logs: `unity_project/Logs/multirobot_*.log`. Timing analysis: `tools/multi_record.py`.

To change the yard, edit the constants at the top of `unity_project/Assets/Editor/BuildPlantYard.cs`, rebuild the scene
(the map is rewritten), and adjust `config/tasks_plant.yaml`.

## Measured (3 robots, 4 tasks, 2026-12-07)

3 of 3 runs completed all tasks, 64-83 s including startup, simulation at real time. Driving averages well below the
0.8 m/s cap (about 0.4-0.5 m/s while moving); not yet tuned.

With 10 tasks: 2 of 2 runs completed all of them, 82 and 86 s, with no "failed to make progress" aborts.

## Not done

Speed tuning, range-limited links, path-length task scoring (straight-line distance is used), camera perception.
