# Nav2 global planner comparison

For the code-level explanation, exact map/costmap distinction, this project's separate Unity maze pipeline, and repeat-run results, see [`ANALYSIS.md`](ANALYSIS.md).

This external randomized-map experiment complements the project's maze timing data in [`PLANNING_COMPARISON.md`](../PLANNING_COMPARISON.md). It uses Nav2's bundled 100 m map and a standalone planner server, so its numbers are not directly comparable with the project's Unity/headless maze runs.

This guide uses Nav2's `tools/planner_benchmarking` experiment and compares four global planner plugins on the same occupancy map and same start/goal pairs:

| ID | Plugin | Search style |
| --- | --- | --- |
| `Navfn` | `nav2_navfn_planner::NavfnPlanner` | Dijkstra by default (can be configured as A*); same plugin as this project's `GridBased` ID |
| `ThetaStar` | `nav2_theta_star_planner::ThetaStarPlanner` | Theta* with line-of-sight shortcuts |
| `Smac2d` | `nav2_smac_planner::SmacPlanner2D` | cost-aware 8-connected grid A* |
| `SmacHybrid` | `nav2_smac_planner::SmacPlannerHybrid` | Hybrid A* with heading and motion constraints |

These do not have identical motion assumptions. In particular, `SmacHybrid` is intended for a car-like / curvature constrained robot. Use this as a comparison of planner behavior with the settings below, not as a universal ranking. The upstream script currently lists a fifth plugin, `SmacLattice`; this experiment omits it to keep the requested set to four and avoid introducing a robot-specific lattice motion-primitive configuration.

## Important version check

The local `navigation2` checkout is on `main` (`git describe` reported `0.2.0-2996-g098196f87`). The `1.3.13` tag is present. The Ubuntu 24.04 machine currently has ROS Jazzy Nav2 apt packages at `1.3.14-1noble.20261109.090519`. That is not a run of the 1.3.13 source tag. The commands below work with the installed Jazzy packages; use the `1.3.13` tag build in the ROS overlay if you need results attributed specifically to 1.3.13. Record the output of `dpkg-query -W ros-jazzy-nav2-planner` with each run.

## Inputs and outputs

Inputs are the bundled [map YAML](maps/100by100_20.yaml) and [PGM raster](maps/100by100_20.pgm), the generated global costmap, plugin configuration, and deterministic random free-space start/goal pairs (`seed(33)`, goal at least 3 m from start). Starts/goals use the `map` frame. The benchmark requires all four planners to return a successful path for a pair; if any fails, that pair is discarded and replaced. This means the accepted set is conditioned on all planners succeeding.

The PGM decides where the map's free and occupied pixels are. The YAML tells Map Server how to interpret those pixels: resolution `0.05 m/cell`, origin `[0, 0, 0]`, `negate: 1`, occupied threshold `0.65`, and free threshold `0.196`. The raster is 2000 by 2000 cells, so the represented area is 100 m by 100 m. No SLAM, lidar mapping, Unity scene, or live map generation runs in this experiment. The upstream Nav2 benchmark folder contains the prebuilt PGM/YAML but no map generator script.

**Map and costmap are related but not the same object.** Map Server publishes the static occupancy grid from the YAML + PGM. Planner Server's global costmap converts that static grid into Nav2 traversal costs and composes `static_layer`, `obstacle_layer`, and `inflation_layer`. The obstacle layer is configured for `LaserScan` on `/scan`, but this launch starts no scan publisher or robot simulator; the test's obstacle information therefore comes from the fixed map. Inflation adds a cost gradient around occupied cells. The exact stock parameters are `robot_radius: 0.22`, `inflation_radius: 0.7`, `cost_scaling_factor: 3.0`, `resolution: 0.05`, and costmap update/publish frequencies `1.0 Hz`.

The upstream `metrics.py` writes three Python pickle files. The included `capture_results.py` writes those three files plus `attempts.csv`, which records every candidate start/goal, accepted index or failing planner/error code, and wall duration. The committed samples store pickles gzip-compressed to keep the review branch smaller; the plot helper reads raw or compressed pickles:

* `results.pickle` / `results.pickle.gz`: 100 groups, each containing four `ComputePathToPose.Result` messages in planner-list order. Each result carries a `nav_msgs/Path`, planning time, and error code.
* `costmap.pickle` / `costmap.pickle.gz`: the `nav2_msgs/Costmap` used to validate starts/goals and score paths.
* `planners.pickle` / `planners.pickle.gz`: planner IDs in result order.

The `plot_results.py` helper in this folder reads those files and creates `summary.csv` plus one PNG per planner. Run it inside a sourced ROS Jazzy environment because Python needs the ROS message classes to unpickle `results.pickle` and `costmap.pickle`.

## Setup / configure

Open Ubuntu 24.04 (WSL is fine). The packages needed by the launch and benchmark scripts are Nav2 bringup, planner plugins, `nav2_simple_commander`, `python3-numpy`, and `python3-transforms3d`. The plotting helper also needs `python3-matplotlib`.

From the Nav2 source workspace, source your underlay and overlay. Example if Nav2 was built with colcon in `~/nav2_ws`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/nav2_ws/install/setup.bash
```

To make a new source build specifically from the requested tag, check out that tag before building the overlay:

```bash
cd ~/nav2_ws/src/navigation2
git fetch origin --tags
git switch --detach 1.3.13
cd ~/nav2_ws
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install --packages-up-to nav2_bringup nav2_simple_commander --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

After sourcing the overlay, check `ros2 pkg prefix nav2_planner` points inside `~/nav2_ws/install` before launching; this keeps the test on the source build rather than the apt package version.

The included `benchmark_plugins.yaml` is the four-plugin override. The included launch file layers it over installed `nav2_bringup/params/nav2_params.yaml`, retaining the base costmap settings while replacing the planner list and plugin types. The block below documents its contents.

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["Navfn", "ThetaStar", "Smac2d", "SmacHybrid"]
    Navfn:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true
    ThetaStar:
      plugin: "nav2_theta_star_planner::ThetaStarPlanner"
      how_many_corners: 8
      w_euc_cost: 1.0
      w_traversal_cost: 2.0
      allow_unknown: true
    Smac2d:
      plugin: "nav2_smac_planner::SmacPlanner2D"
      tolerance: 0.25
      allow_unknown: true
      max_iterations: 1000000
      max_on_approach_iterations: 1000
      cost_travel_multiplier: 2.0
    SmacHybrid:
      plugin: "nav2_smac_planner::SmacPlannerHybrid"
      tolerance: 0.25
      downsample_costmap: false
      allow_unknown: true
      max_iterations: 1000000
      motion_model_for_search: "DUBIN"
      angle_quantization_bins: 72
      minimum_turning_radius: 0.4
      analytic_expansion_ratio: 3.5
      analytic_expansion_max_length: 3.0
      cost_travel_multiplier: 2.0
```

The stock upstream `planning_benchmark_bringup.py` loads the *installed* `nav2_bringup` parameter file and does not accept a config argument. Use the included launch file instead. It layers `benchmark_plugins.yaml` over the installed base params and starts map server, planner server, lifecycle manager, and the two static TF links (no RViz). Its default map is the bundled copy in `maps/`:

```bash
REPO=/path/to/terrain_nav_project
ros2 launch "$REPO/docs/planner_benchmarking/benchmark.launch.py"
```

Confirm the planner server logs show all four plugin IDs loaded before collecting data. The launch uses identity static transforms `map -> odom -> base_link`; this provides the frames needed by costmap/planner code, not a simulated moving robot.

The included `capture_results.py` runs the shared four-planner query loop with the map, pair count, seed, and output folder passed on the command line. It defaults to the upstream seed (`33`) and 100 accepted pairs. Start with 3 pairs to smoke-check, then run 100 for the benchmark. Keep the planner launch running in a second terminal:

```bash
REPO=/path/to/terrain_nav_project
python3 "$REPO/docs/planner_benchmarking/capture_results.py" \
  --map "$REPO/docs/planner_benchmarking/maps/100by100_20.yaml" \
  --pairs 100 --seed 33 --output ~/planner_runs/run_001
```

For a short smoke run, change `--pairs 100` to `--pairs 3`. The map loader resolves the PGM relative to the YAML. Keep a copy of `benchmark_plugins.yaml` with the run outputs too.

## Process and plot

```bash
REPO=/path/to/terrain_nav_project
python3 "$REPO/docs/planner_benchmarking/plot_results.py" \
  --input ~/planner_runs/run_001 --output ~/planner_runs/run_001/plots
```

The plot helper emits `summary.csv`, `Navfn.png`, `ThetaStar.png`, `Smac2d.png`, and `SmacHybrid.png`. CSV metrics are average path length in metres, average planner-reported planning time in seconds, and average / maximum sampled costmap cost along each path. The path images show the costmap and that planner's 100 paths. These are planner-server planning times, not end-to-end navigation times.

The repeat run's [attempt audit](run_1.3.14_repeat_100pairs/attempts.csv), [summary CSV](run_1.3.14_repeat_100pairs/plots/summary.csv), and [four planner path plots](run_1.3.14_repeat_100pairs/plots/) are committed with this guide.

## Caveats found in the upstream scripts

* The upstream `metrics.py` and included capture script rely on the private `BasicNavigator._getPathImpl()` method. A Nav2 API change may require adapting the call.
* The stock `process_data.py` overlays every planner's paths in one plot and calls `plt.show()`; it does not save separate graph files. Use the supplied helper for saved per-planner PNGs and CSV.
* Upstream only saves accepted successful cases, not failed attempts. The included capture script additionally writes an `attempts.csv` audit trail. Save the plugin YAML and package version alongside outputs for reproducibility.
* The upstream sampler assumes zero map origin and has no timeout when it cannot find a valid cell. The included capture script uses the map origin and stops after `--max-attempts`. The bundled benchmark maps have zero origin. The `100by100_20` map is 2000x2000 cells at 0.05 m/cell (100 m by 100 m); the 100-cell buffer leaves the sampling region away from map borders.
* `SmacHybrid` and `SmacLattice` have robot model settings. Change minimum turning radius / motion model to match your robot before treating path feasibility as meaningful.

## Run completed in this environment

I started the included launch file on Ubuntu 24.04.5 / ROS Jazzy, confirmed the planner server activated all four plugin IDs, and collected 100 shared successful start/goal pairs (103 attempts, seed 33). The active planner binaries were the installed Nav2 1.3.14 apt packages, not the 1.3.13 source tag. Two runs are saved in `run_1.3.14_100pairs/` and `run_1.3.14_repeat_100pairs/`. Their endpoint coordinates and path pose counts match exactly; path-length and sampled-cost summaries also match. Reported planning times changed between runs, so do not claim a stable speed winner from them.

| Planner | Mean length (m) | Mean planning time (s) | Mean cost | Mean max cost |
| --- | ---: | ---: | ---: | ---: |
| Navfn | 48.384 | 0.0528 | 0.074 | 23.39 |
| ThetaStar | 48.318 | 0.0463 | 0.851 | 51.02 |
| Smac2d | 49.582 | 0.0655 | 3.094 | 47.32 |
| SmacHybrid | 49.609 | 0.0567 | 1.168 | 53.69 |

These numbers are descriptive for this map and parameter set. The 100 accepted pairs were selected by requiring every planner to succeed. `SmacHybrid` used Dubins motion and a 0.4 m turning radius; change this to match your robot before drawing conclusions about feasibility. Planner startup also logged that the 20 Hz expected loop frequency was missed on some calls; the table reports the planner-reported `planning_time`, not the outer service-call interval.
