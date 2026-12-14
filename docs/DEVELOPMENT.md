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
5. **Score** it with the same planners, controllers, maps and trial count, into another file.
6. **Compare:** `python3 tools/report.py results/before.csv results/after.csv`
7. **Confirm** a promising result in Unity with `--sim unity`.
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

## Keeping comparisons fair

- Change one thing at a time.
- Put anything all algorithms share in `config/nav.yaml`.
- A change to the robot, lidar or a map must be made for both simulators; check with `python3 tools/check_parity.py`.
- Keep the CSV files. `benchmark.py` adds to an existing file, so use a new `--out` for each variant or delete the old one.

## When a run fails

- `NOT RUN` means the setup failed, not the algorithm. Read `unity_project/Logs/launch.log`.
- "has other columns": the CSV was made by an older version of the benchmark. Choose another `--out`.
- `reached` is 0: watch the same map in RViz to see where the robot gets stuck.
