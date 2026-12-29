# Development guide

How to add your own algorithm or rule and show whether it helps. To install, see the [README](../README.md); to learn
how the parts fit together, see [ARCHITECTURE.md](ARCHITECTURE.md).

Run all commands from the repository root. In every new terminal:

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
```

Build after adding a file or editing `setup.py`, a scenario or a settings file:

```bash
cd ros2_ws && colcon build --symlink-install && cd ..
```

## Adding a map

Copy a file in `ros2_ws/src/terrain_nav_bringup/scenarios/`, edit it and build. The format is in the
[README](../README.md#scenarios). Use `unmapped` for an obstacle the robot must discover with its lidar. A file whose
name starts with `arena_` is run by the benchmark only when you name it with `--scenario`.

## The work cycle

1. **Branch:** `git switch -c exp/<your-idea>`
2. **Baseline:** score the code as it is, before you change it.
   ```bash
   python3 tools/benchmark.py --planner Smac2D --controller RPP --scenario gap dense moving --trials 10 --out results/before.csv
   ```
3. **Change** one thing.
4. **Watch** it in RViz: `ros2 launch terrain_nav_bringup bringup.launch.py scenario:=dense`, then add your setting.
   The blue ring is the lidar range (3.5 m); in Unity it shows in the Scene view, and in the Game view with Gizmos switched on.
5. **Score** it with the same planners, controllers, maps and trial count, into another file.
6. **Compare:** `python3 tools/report.py results/before.csv results/after.csv`
7. **Confirm** a promising result in [Unity](#testing-in-unity).
8. **Test:** `tools/run_tests.sh` (Unity editor closed), then open a pull request.

Use one trial only to check that something runs. Runs differ from one another, so use 10 before you claim a change helps.

## Which kind of change is yours?

| You want to | Do | You write |
|---|---|---|
| Tune a setting | [Settings](#settings) | nothing |
| React to what the robot sees, while driving | [A node beside Nav2](#a-node-beside-nav2) | Python |
| Use another algorithm that Nav2 already has | [Another Nav2 algorithm](#another-nav2-algorithm) | YAML and a few lines |
| Compute the path or the speed your own way | [Your own planner or controller](#your-own-planner-or-controller) | C++ |

## Settings

`--set` changes a setting for one benchmark and records it in the `variant` column:

```bash
python3 tools/benchmark.py --planner Smac2D --controller RPP --scenario gap --set algorithm.RPP.lookahead_dist=0.4
python3 tools/benchmark.py ... --set speed.max_linear=0.8,costmap.inflation_radius=0.4
```

The launch takes the same thing as `set:=...`. To change a setting for good, edit
`ros2_ws/src/terrain_nav_bringup/config/nav.yaml` if all algorithms share it, or
`ros2_ws/src/terrain_navigation/config/nav2_params.yaml` if it belongs to one algorithm.

### Run several simulators at once

The Python simulator is light, so several runs fit on one computer. One command starts N parts, each with its own ROS
domain, 15 s apart (Nav2 starting in all parts at the same moment is the likeliest cause of a trip that does not start), and
waits for them. They write `runs_1.csv`, `runs_2.csv` ... and `log_1.txt` ... into one folder, and `make_report.py` reads them all:

```bash
tools/run_shards.sh 3 results/my_study --planner NavFn Smac2D --controller VO_TTC RPP --trials 30
# seeds 11 to 14 only: add  --first 11 --trials 4
```

Ctrl-C stops the parts it started and nothing else; run the same line again to continue. A trip that could not be run is
tried 3 times, with a pause, and then once more in a second pass, so none should be missing at the end: `rows:` at the end of
the output should equal the number you planned. The launch log of every failed attempt is kept in `<folder>/failed/`.

**Check the load.** The Python simulator keeps time with the wall clock, so a busy machine could change the results. Run the
same 20 trips (`--trials 10`, two maps, one controller) once with 1 part and once with 3 into two folders, then compare
`reached`, `collisions` and `time_s` row by row. Use a number of parts only if at least 19 of 20 trips agree on clean or not
and the mean time differs by under 0.5 s. 3 parts passed this check (see `results/load_check/`).

Do not do this with Unity: one editor runs one simulation. Do not run anything heavy beside it either: Nav2 then answers
too slowly and trips fail to start.

### How a trip is drawn

The trial number is the seed. For one map and seed every planner and controller meets the same trip: each mover starts at
its own point on its track, with its speed multiplied by 0.85 to 1.15 (never above 0.5 m/s), and the goal moves up to
0.3 m sideways (`trial_world` in `benchmark.py`; the copy of the map is in `<folder>/maps/trip<seed>/`). A draw with no way
through for a robot that may wait is replaced (`scenario.solvable`), and `solvable` is written to `runs.csv` next to `seed` and
`wall_s`. The robot's own start pose is fixed. The report's paired table compares controllers on these shared trips.
`python3 tools/power.py` says how many trips are enough; the plan is in [ANALYSIS_PLAN.md](ANALYSIS_PLAN.md).

### Speed

`speed.max_linear` is 0.5 m/s and `max_angular` 1.5 rad/s, the old baseline: faster than a real TurtleBot3 Waffle Pi
(0.26 m/s, 1.82 rad/s, [ROBOTIS e-manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/)), chosen
so a trip is short. The lidar range is 3.5 m, like its LDS-01. Every algorithm gets the same limits. The fastest mover on any map goes
as fast as the robot (0.5 m/s); the slow ones 0.12 to 0.2 m/s. If you change the robot's speed, scale the mover speeds in the maps
by the same factor. A 0.26 m/s run is possible with `--set speed.max_linear=0.26`, but then the movers are about 2x too fast for it.

## A node beside Nav2

A node reads what the robot senses and changes how Nav2 behaves. The example is
`ros2_ws/src/terrain_nav_bringup/terrain_nav_bringup/adaptive.py`, an **adaptive safety distance**:

- it reads `/scan`;
- `radius_for()` takes the 10th closest reading, multiplies it by 0.6 and keeps the result between 0.3 and 0.7 m;
- it sets that as `inflation_radius` of the local costmap, which the controller uses. The planner's global costmap
  stays as it was.

The 0.6, 0.3 and 0.7 are starting guesses, not tuned values. Turn it on with `adaptive:=true` (launch) or `--adaptive`
(benchmark):

```bash
python3 tools/benchmark.py --planner Smac2D --controller RPP --scenario gap dense moving --trials 10 --adaptive --out results/after.csv
```

While it runs, the launch output shows each new radius. With `--adaptive`, the node replaces any
`costmap.inflation_radius` you set for the local costmap.

### A controller written as a Python node: team_controllers

`ros2_ws/src/team_controllers/` shows the other way to add a controller, without C++ ([how they decide](CONTROLLERS.md)).
With `controller:=VO_TTC` (or `AdaptiveHybrid`, `StopWait`, `VFH`, `APF`, the floor baseline `PurePursuit`, and our `Swerve` and `AdaptiveSwerve`), Nav2 still plans and decides when the goal is
reached, but its controller's commands are sent nowhere and our node drives. The velocity smoother and collision monitor
stay in place. Nav2's recovery moves (spin, back up) have no effect. The node sees the world only through the lidar and `/odom` (`scan_walls.py`: points that arrived where it was empty are tracked as moving obstacles, the rest are walls); it uses no map and no simulator position.

```bash
python3 tools/benchmark.py --planner Smac2D --controller VO_TTC --scenario moving --trials 4 --out results/vo.csv
```

To add one: write a class with `step(t, pose, vel, tracks, wps) -> (v, w)` in its own file (start from `stop_wait.py`),
add it to `CONTROLLERS` in `node.py` and to `TEAM_CONTROLLERS` in `terrain_nav_bringup/nav_config.py`.
The teammate's ones can be compared with their source by `python3 tools/check_against_teammate.py`.

### To add your own node, for example one that switches controllers

1. Copy `adaptive.py`. Keep the decision in a plain function, as `radius_for()` is, so that it can be tested.
2. Add it to `console_scripts` in `ros2_ws/src/terrain_nav_bringup/setup.py`.
3. In `launch/bringup.launch.py`, add an on/off argument that starts it (search for `adaptive`).
4. In `tools/benchmark.py`, add a matching option (search for `adaptive`).
5. Add a test like `test/test_adaptive.py`.

To switch algorithms while driving, publish the name to `/controller_selector` or `/planner_selector`, which Nav2's
default behavior tree listens to. We have not tried this yet. `RPP`, `MPPI`, `Graceful`, `Smac2D`, `SmacHybrid` and
`ThetaStar` go by their own names. `DWB` and `NavFn` sit in the default slots, which the launch overwrites with your
chosen pair, so launch with `controller:=DWB planner:=NavFn` if your node needs them (then named `FollowPath` and
`GridBased`).

## Another Nav2 algorithm

1. Add its block to `nav2_params.yaml` and list it under `planner_plugins` or `controller_plugins`.
2. Add its name to `PLUGINS` in `terrain_nav_bringup/nav_config.py`.
3. Add its name to `PLANNERS` or `CONTROLLERS` at the top of `tools/benchmark.py`.
4. For a controller, also give it the shared speed limits in `nav2_params()` in `nav_config.py`. Each controller names
   them differently, and without this the comparison is not fair.

## Your own planner or controller

Nav2 loads planners and controllers as C++ plugins. The easiest start is a copy of an existing one, such as Regulated
Pure Pursuit, as a new package in `ros2_ws/src/`. Change its class and package names, change the part you care about,
then register it as in [Another Nav2 algorithm](#another-nav2-algorithm). The
[Nav2 plugin tutorials](https://docs.nav2.org/plugin_tutorials/index.html) explain the interface.

Do this once the benchmark shows a weakness of the existing algorithms that settings and nodes cannot fix.

## Testing in Unity

You need Unity 6000.0.84f1; open the `unity_project/` folder with it. Build the ROS workspace first (top of this page).

### Watch one run

1. In a terminal: `ros2 launch terrain_nav_bringup bringup.launch.py sim:=unity scenario:=gap planner:=Smac2D controller:=RPP`
2. In Unity: open `Assets/Scenes/Scenario.unity`.
3. **TerrainNav > Choose Map...** and pick the same map (`gap.json`). If the two differ, Nav2 plans on one map while the
   robot drives in another.
4. Press **Play**, then in RViz click **2D Goal Pose** and click on the map. Or add `auto_goal:=true` to step 1, and the
   robot drives to the map's own goal as soon as Play is on.

The robot should drive in both windows. For another run, stop Play and the launch, then start both again.

### Run the demo

`tools/demo.sh [6|10|dense] [unity|python] [controller]` starts AdaptiveHybrid (or the controller you name, such as `Swerve` or `AdaptiveSwerve`) with NavFn on `demo_6`, `demo_10` or `demo_dense` (20 posts and 7 movers) and sends endless trips to random goals.
For smooth dodging: `tools/demo.sh dense unity Swerve`.
Without a map for the planner: `tools/demo.sh dense unity Swerve map:=false` (`map:=false` works with every launch; `tools/benchmark.py --no-map` measures it). NavFn then starts with an empty map of the same size and adds the walls and posts the lidar sees.
With the Unity editor open it presses Play; otherwise press Play yourself. On screen: the mode (green RPP or CRUISE, amber WAIT or STOP, red VO or SWERVE, purple MPPI) and why,
the NavFn plan (green line), the next 2 s of the command or, for Swerve, the 4 s path it chose (yellow), the 3.5 m lidar range (blue), the robot's body and the radius it keeps free of movers, and a circle around each
tracked mover at the size the robot estimates (red: the one that caused the mode, orange: the others; pale: where it will be in 2 s). The panel has the legend;
if it is cut off, set the Game view's Scale to 1x or enlarge the view.
**Pause** sets `Time.timeScale` to 0 (Unity's `/clock` stops, so Nav2 and the controller stop too); **Speed** halves the time; **Restart** puts the robot and
movers back at the start and sends a new goal. Restart makes `/odom` jump, so for about 2 s the controller may mistake walls for movers.
To add a demo map, copy `demo_6.json`, keep rails sweeping wall to wall, and run `pytest bringup/test/test_scenario.py`.
`python` instead of `unity` uses RViz (no pause button).
After changing a script in `Assets/Scripts/Demo/`, rebuild the scene with **TerrainNav > Build Scenario Scene** only if you add a component.

### Score runs

```bash
python3 tools/benchmark.py --sim unity --editor --planner Smac2D --controller RPP --scenario gap wall --trials 3 --out results/unity.csv
```

With `--editor` the benchmark starts and stops Play in your open editor and picks the map itself. It needs the `unity`
command-line tool. Without `--editor`, close the editor first; the benchmark then starts Unity without a window.
Stop any launch of your own before either one. **Choose Map...** shows the benchmark's last map afterwards.

### Check that Unity matches the Python simulator

Do this after changing the robot, the lidar or how maps are built:

```bash
python3 tools/check_parity.py --scenario wall --editor
```

It drives both with the same commands. Aim for a median lidar difference under 0.05 m and end positions within 0.10 m.

### Unity code tests

In the editor: **Window > General > Test Runner > EditMode > Run All**. From a terminal, with the editor closed,
`tools/run_tests.sh` runs these and the ROS tests.

### If something is wrong

| What you see | Try |
|---|---|
| "port 10000 is in use" | Stop the other launch |
| The robot does not move | Check that Play is on and the launch has `sim:=unity` |
| The wrong obstacles appear | **Choose Map...**, then press Play again |
| The benchmark exits early | Read `unity_project/Logs/launch.log`; without `--editor` also `unity.log` |

## A study with charts and a report

Put everything in one folder, then turn it into a PDF:

```bash
MAPS="moving course arena_p6_slow arena_p7_fast"
python3 tools/benchmark.py --sim unity --editor --planner Smac2D --scenario $MAPS --trials 4 --out results/my_study/runs.csv
python3 tools/plan_routes.py --scenario $MAPS --out results/my_study     # planner routes and a picture of each map
python3 tools/make_report.py results/my_study
```

First write `results/my_study/findings.md` with your question and conclusions. It is plain text with `# title`,
`## heading`, `- bullet` and `| table |` blocks (first row is the header); a line `[charts]`, `[maps]`, `[shortlist]` or `[paired]` puts the charts, map pictures or the shortlist table there.

**Paths and loops:** every trip's path is saved in `paths/` and `make_report.py` draws all of them on each map
(`charts/paths.png`). A trip that **looped** (its path came back within 0.3 m of a place it left 2 m of driving earlier:
circling, or going back and forth) is drawn dashed, counted in the `Looped` column, is never *clean*, and is listed in
`looped_runs.csv`. The rule is `looped()` in `scenario.py`.

**Choosing the best pair:** the shortlist rule was fixed before the 0.8 m/s results. The most clean trips (arrived, no contact) lead; every
controller whose 95 % range overlaps the leader's is tied with it; ties are ordered by time. Nav2's controllers and the
teammate's are listed apart. A line `[paired]` in `findings.md` adds the same-trip comparison of every pair of controllers (see [ANALYSIS_PLAN.md](ANALYSIS_PLAN.md)). Several tied controllers mean there is no clear winner yet: confirm the
shortlist with more trips before building on one.

## Keeping comparisons fair

- Change one thing at a time.
- Put anything all algorithms share in `config/nav.yaml`.
- A change to the robot, lidar or a map must be made for both simulators; check with `python3 tools/check_parity.py`.
- Keep the CSV files. `benchmark.py` adds to an existing file, so use a new `--out` for each variant or delete the old one.

## When a run fails

- `NOT RUN` means the setup failed, not the algorithm. Read the log kept in `<folder>/failed/`, or `unity_project/Logs/launch.log` for the last one. A trip where the robot never moved is also NOT RUN.
- "has other columns": the CSV was made by an older version of the benchmark. Choose another `--out`.
- `reached` is 0: watch the same map in RViz to see where the robot gets stuck.
- A trip also ends as failed when the robot stays within 0.3 m of one spot for 20 s (`STUCK_TIME`, `STUCK_DIST` in
  `tools/benchmark.py`), so a stuck robot does not wait for the 90 s limit. `time_s` is then the time it stopped.
- Unity start-up: the collision monitor stays "invalid source" about 12 s after Nav2 says it is active, so the robot would stand still. `benchmark.py` waits 15 s in Unity (not needed in the Python simulator) after Nav2 is active and before it first asks for a plan: the teammate's controllers start driving as soon as a plan exists, so a wait after the plan would let them reach the goal before the trip starts. Unity time scale 2× was tried and failed (robot never moved), so trips run at 1×: about 35 s each.
