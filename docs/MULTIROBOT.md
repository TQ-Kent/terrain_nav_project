# Multi-robot task allocation (CBBA) in Unity

Merged into `main` (2026-12-07). Reference implementation:
`/home/ken/robotic/cbba_test` (Choi, Brunet, How 2009), vendored in `terrain_multirobot/terrain_multirobot/cbba/`.

## Status (2026-12-07)

| Part | State |
|---|---|
| CBBA allocator per robot (`allocation.py`), async tests | done (random cases, 3 robots x 6 tasks: every task once, robots agree, score within 5 % of the lock-step reference) |
| Messages, `cbba_agent`, `task_publisher`, `tf_relay` nodes | done, run with Nav2 and Unity |
| Static maze map from the layout file (`map_tools.py`) | done, tested against the headless simulator's wall grid |
| Per-robot Nav2 params and `bringup_multirobot.launch.py` | done, 3 robots drive |
| Unity: namespaced topics and TF, 2/3/4-robot menus, task markers, any maze size | built; 3 robots run (marker appearance not re-checked on 2026-12-07) |
| Automated end-to-end test (`tools/test_multirobot.py`) | `--editor` mode passed once: 10 of 10 tasks, 229 s including startup; batch mode (editor closed) not yet run |
| Robot-robot avoidance, `localization:=slam`, range-limited links, path-length scoring | not done |

## How it fits together

- Unity publishes one global `/tf`. With a `RobotNamespace` component on a robot, its topics are `/robotK/scan`, `/robotK/cmd_vel` and its frames `robotK/base_link`, ... `map` and `odom` stay shared (`map` -> `odom` identity, `odom` = Unity world origin), so a robot's pose in `map` is its true pose.
- Nav2's `navigation_launch.py` reads `/robotK/tf`, so `tf_relay` copies the global TF there. The launch pushes the namespace itself (that file does not).
- v1 uses a known map (`map_server`, `/map`) so every task point is reachable; no SLAM or exploration. Task points are in the map frame (robot 0's start).
- Each `cbba_agent` loops at 2 Hz: read the other robots' `/cbba/messages`, resolve conflicts, bid, broadcast. When its state is unchanged for 6 steps and it has heard every robot, it sends its path to its own Nav2 task by task. Scoring uses straight-line distance (a wall makes this wrong; path-length scoring is next).

## Run

Automated (3 robots, big maze; passes when all 10 tasks are done). With the Unity editor open on the project:
```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash     # after colcon build
python3 tools/test_multirobot.py --editor                                 # --min-done 8 loosens the pass mark
```
Logs: `unity_project/Logs/multirobot_*.log`.

Manual:

Large 20 m maze (10 x 10 cells, 10 tasks, no goal marker; tasks shown in Unity as orange discs that turn green with the robot number when done):
```bash
python3 tools/gen_maze.py --seed 301 --cells 10 --loops 8 --out tools/mazes/maze_big10_s301.txt   # already in the repo
# Unity: TerrainNav > Build Multi-Robot Scene From Layout (3 robots)... > tools/mazes/maze_big10_s301.txt
#        open Assets/Scenes/Maze_big10_s301_3robots.unity, press Play
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch terrain_multirobot bringup_multirobot.launch.py robots:=3 profile:=reliable \
  layout:=$PWD/../tools/mazes/maze_big10_s301.txt tasks:=tasks_big.yaml bundle:=4
```
Seed-42 maze (12 m): `TerrainNav > Build Maze Scene (3 robots)`, then launch with the defaults (`tasks_demo.yaml`).
Press Play again before every run. The launch uses ROS domain 44 with subnet discovery (not `ROS_LOCALHOST_ONLY`); ROS commands you
run by hand need `export ROS_DOMAIN_ID=44 ROS_LOCALHOST_ONLY=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`. Stop the launch with
`kill -TERM <launch pid>`; its child processes can outlive it, so check with `pgrep -af nav2_`.

Test on the seed-42 maze, 3 robots, `Smac2D` + `RPP`, profile `reliable` (2026-10-26): agreement reached, 3 of 4 tasks done; robot 2 got stuck
after task 2 ("Failed to make progress"), cause not confirmed. Robot 0 got no task (farthest away). One run only.

## Why robots stall and move slowly (big map, 3 robots, 2026-10-26)

Two runs on `maze_big10_s301` with `rpp.use_rotate_to_heading=true`: 8 of 10 tasks, then 6 of 10. Second run recorded with
`tools/multi_record.py` (samples every 0.2 s; analysis sorts each robot's time while a goal was active):

| Robot | moving | rotating in place | held at 0 by the Collision Monitor | controller silent |
|---|---|---|---|---|
| 0 | 54 % | 7 % | 29 % | 9 % |
| 1 | 59 % | 35 % | 0 % | 6 % |
| 2 | 34 % | 12 % | 38 % | 16 % |

- **Stalls (robots 0 and 2; failed tasks 1, 4, 6, 9):** the controller keeps asking for 0.8 m/s while the final command is 0 and the
  monitor state is `VelApproach` (approach). The nearest lidar point is 0.17-0.23 m, a wall: the map has 0.15 m (robot 0, (4.6, -7.0)) and
  0.3 m (robot 2, (14.6, -10.5), a 1.5 m corridor) to the wall, other robots were mostly > 1.8 m away. The same spots stalled in both runs
  (robot 0 at (4.5, -7.0) in both; robot 1 at (4.3, -7.5) in run 1). It is the single-robot wall-lock from `SESSION_2026-10-19.md` case 3,
  not robot-robot interference and not the maze geometry (the scan matches the map: 0 % of lidar hits off a map wall).
  The path or the RPP arc hugs a wall and the monitor then allows no motion. The exact trigger inside the monitor was not isolated.
- **Slow robot 1:** no monitor holds; it spent 35 % of its active time rotating in place. This run had `use_rotate_to_heading=true`
  (the `reliable` profile has it false), and its median request when moving was 0.39 m/s. The rotate setting was chosen on a guess and did not
  clearly help (8/10 run 1, 6/10 run 2, one run each).
- **Machine load:** the simulation ran at 1.00x real time, but the load average was about 9. The controllers ran at 5-7 Hz (target 10) and the
  planners at 1-3 Hz (target 5). Three Nav2 stacks start docking, route and waypoint servers that nothing here uses.

Tool: `python3 tools/multi_record.py record /tmp/run 3 230` while the launch runs, then `... analyze /tmp/run` (domain variables as above).

## Lean stack + rotate-to-heading off (big map, 3 robots, 2026-10-26)

`bringup_multirobot.launch.py` now starts only the Nav2 servers the robots use (`lean:=true`, default; `lean:=false` gives the stock stack), and
the `reliable` profile's `use_rotate_to_heading=false` applies again. One run, `bundle:=4`, recorded with `multi_record.py`:

| | run 1 (rotate on, stock) | run 2 (rotate on, stock) | run 3 (rotate off, lean) |
|---|---|---|---|
| tasks done | 8 of 10 | 6 of 10 | **10 of 10** |
| last task, s after agreement (R0/R1/R2) | 151/132/202 | 100/125/193 | 164/111/194 |

- Load average about 5 (was about 9); sim speed 1.14x.
- Windowed to active goals: held by the Collision Monitor 0 % (R0), 0 % (R1), 16 % (R2); rotating in place 4-6 %.
- Median speed while moving 0.36-0.39 m/s (90th percentile above 0.8): the controller seldom reaches the cap; loops still below target rate.
- Robots 0 and 1 came within 0.13 m of each other (no robot-robot avoidance yet).

## Wall clearance fix (2026-10-26)

`costmap.inflation_radius=0.7` and `planner.Smac2D.cost_travel_multiplier=4` are now launch defaults (`set:=` still wins). Same scenario, one run:

| | run 3 (0.5 m, multiplier off) | run 4 (0.7 m, multiplier 4) |
|---|---|---|
| tasks done / failed | 10 / 0 | 10 / 0 |
| last task, s after agreement (R0/R1/R2) | 164/111/194 | 73/95/93 |
| held by monitor while a goal was active (R0/R1/R2) | 0/0/16 % | 0/0/3 % |
| median speed while moving | 0.36-0.39 m/s | 0.84 / 0.35 / 0.80 m/s |
| closest to another robot | 0.13 m | 1.9 m |

Total time to finish all tasks fell from 194 s to 95 s. Robot 1 still moves at about 0.35 m/s (cause not looked at). One run only.

## Changes against the reference `cbba/`
`main.py` was left out; the rest is unchanged. `simulation.simulate()` stays as the offline oracle used in the tests; the robots do not use it.

## Known single-robot issues that carry over
Start-cell wall lock, RPP `collision ahead` silences, 31-74 s spread on one maze: `SESSION_2026-10-19.md` sections 3 and 9, `GOVERNOR.md`.
