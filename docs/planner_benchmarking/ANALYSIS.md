# What the benchmark actually runs

This is a ROS 2 planner-server experiment driven by a Python client. The Python file does not simulate a robot or implement the planner algorithms. It asks the ROS action server for paths; Nav2's C++ planner plugins do the search. There is no Unity, headless robot simulator, SLAM, controller, BT Navigator, velocity smoother, or physical robot in this experiment.

## Pipeline and map inputs

```text
maps/100by100_20.yaml + maps/100by100_20.pgm
                 │
                 ▼
        Nav2 Map Server (/map)
                 │
                 ▼
  Planner Server global_costmap
  static + obstacle + inflation layers
                 │
                 ▼
 BasicNavigator Python client sends
 100 shared start/goal queries to each
 Nav2 C++ planner plugin, in sequence
                 │
                 ▼
 Path, planner-reported planning_time,
 result pickle, attempt CSV and plots
```

The exact map inputs are included here: [`maps/100by100_20.pgm`](maps/100by100_20.pgm) contains the pixel geometry; [`maps/100by100_20.yaml`](maps/100by100_20.yaml) gives resolution, origin and occupancy thresholds. The PGM is 2000 × 2000 cells at 0.05 m/cell, representing 100 × 100 m. Its bytes match the `navigation2` 1.3.13 tag's upstream map file. There is no live map-generation step in this run, and the Nav2 benchmarking folder contains no generator for this raster.

The map and the costmap are **not the same thing**:

| Object | What it contains here | Source / settings |
| --- | --- | --- |
| Static occupancy map | Free/occupied/unknown map pixels | Map Server loads the included YAML and PGM. |
| Global costmap | Planner traversal-cost cells composed from layers | Stock Jazzy `nav2_params.yaml`: `static_layer`, `obstacle_layer`, `inflation_layer`; 0.05 m resolution; frame `map`; robot base frame `base_link`; circular `robot_radius=0.22 m`; `inflation_radius=0.7 m`; `cost_scaling_factor=3.0`; update and publish at 1 Hz. |
| Dynamic sensor marking | Would add/clear obstacles from `/scan` | The stock obstacle layer is configured for LaserScan marking and clearing on `/scan`, but this benchmark launch starts no scan publisher. No lidar data is used to create or update the map. |

Inflation converts distance from occupied cells into a graded cost field for planning. The YAML + PGM define the fixed environment; the layered costmap derives the grid costs that plugins search. `costmap.pickle.gz` is the actual costmap message captured during the run.

The launch starts only Map Server, Planner Server, lifecycle manager, and identity TF links `map -> odom -> base_link`. The benchmark starts in a clean WSL ROS graph and does not launch a sensor node. It also does not launch a Smoother Server. Any smoothing performed internally by an individual plugin is part of that plugin's returned path and its own defaults.

This differs from the project's Unity/headless maze configuration. The project uses [`ros2_ws/src/terrain_navigation/config/nav2_params_maze.yaml`](../../ros2_ws/src/terrain_navigation/config/nav2_params_maze.yaml), where NavFn is called `GridBased`, `use_astar=true`, unknown cells are disallowed, the inflation radius is 0.55 m, and SmacHybrid's minimum turning radius is 0.15 m. The standalone comparison below instead uses NavFn Dijkstra, permits unknown costmap cells, and sets SmacHybrid's minimum turning radius to 0.4 m. The project maze run also uses live simulated `/scan`; these results do not describe that pipeline.

## Run environment and exact inputs

| Item | Value |
| --- | --- |
| Operating system | Ubuntu 24.04.5 LTS in WSL |
| ROS distribution | Jazzy |
| Runtime Nav2 | Installed apt packages; `ros-jazzy-nav2-planner` 1.3.14-1noble.20261109.090519 |
| Nav2 source tag | `1.3.13` was inspected for algorithm source and its map file was verified identical; its C++ binaries were **not** used for these measurements. |
| Map | `maps/100by100_20.yaml` plus `maps/100by100_20.pgm`, 2000 × 2000, 0.05 m/cell, origin 0,0,0 |
| Start/goal sampling | Seed 33; free costmap cells with cost < 210; 100-cell edge margin; Euclidean separation > 3 m; random start and goal yaw |
| Pair acceptance | Query plugins in order Navfn, ThetaStar, Smac2d, SmacHybrid. Keep a candidate only when all four return a path; otherwise discard and try another. |
| Robot collision model | Global costmap uses a circular 0.22 m radius. There is no moving robot in the test. |
| Hybrid motion model | DUBIN; 72 heading bins; minimum turning radius 0.4 m; analytic expansion ratio 3.5; max analytic expansion length 3.0 m |

The committed `attempts.csv` records accepted and rejected candidates, sampled poses/yaws, the first failing planner/error code, and wall time for each candidate. `results.pickle.gz` contains 100 accepted groups × 4 `ComputePathToPose.Result` messages, `costmap.pickle.gz` contains the costmap, and `planners.pickle.gz` preserves result order. The plot script accepts either plain or gzip-compressed pickle files.

## Planner configuration and algorithm decisions

| Planner ID | Plugin / this run's important settings | What makes a path |
| --- | --- | --- |
| `Navfn` | `NavfnPlanner`; `use_astar=false` (therefore Dijkstra propagation); `tolerance=0.5`; unknown allowed | Propagates a navigation potential across the 2D cost grid from the goal, then extracts a downhill path from the start. It optimizes grid traversal cost, but has no heading or minimum-turn-radius state. `Navfn` is the same C++ plugin this project selects as `GridBased`; the ID is only different. |
| `ThetaStar` | `ThetaStarPlanner`; 8 corner/neighbor directions; Euclidean weight 1; traversal weight 2; unknown allowed | Expands a grid search, then checks whether a node can connect by line of sight to its grandparent. If every crossed cell is safe and that route is cheaper, it skips the intermediate grid parent. That avoids much of the grid-edge zigzag without enforcing vehicle curvature. |
| `Smac2d` | `SmacPlanner2D`; 8-connected 2D A*; `cost_travel_multiplier=2`; tolerance 0.25; unknown allowed | A* uses accumulated traversal cost plus a goal heuristic over `(x,y)` cells. It is cost-aware and suitable for circular/holonomic-style planning, but does not represent heading or a turning radius. |
| `SmacHybrid` | `SmacPlannerHybrid`; Dubins; 72 angle bins; minimum radius 0.4 m; cost multiplier 2; tolerance 0.25; max iterations 1,000,000; plugin default max planning time 5 s | A* searches discretized `(x,y,theta)` states. Neighbor actions are motion-model arcs, collision checked against the costmap. Analytic Dubins expansions can connect a search node toward the goal when the curve is valid and within configured limits. This pays for heading/curvature constraints with a larger search space. |

The upstream Nav2 source for the actual decision loops is linked here at tag 1.3.13:

* [NavFn plugin wrapper `createPlan`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_navfn_planner/src/navfn_planner.cpp#L134) and [Dijkstra/A* propagation](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_navfn_planner/src/navfn.cpp#L575).
* [Theta* search loop](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_theta_star_planner/src/theta_star.cpp#L48), [parent reset with line-of-sight shortcut](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_theta_star_planner/src/theta_star.cpp#L92), and [line-of-sight cell safety checks](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_theta_star_planner/src/theta_star.cpp#L180).
* Shared [Smac A* open-set/search loop](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/a_star.cpp#L261), [Smac2D entry point](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/smac_planner_2d.cpp#L202) and [2D cell traversal/neighbor code](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/node_2d.cpp#L68).
* [SmacHybrid entry point](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/smac_planner_hybrid.cpp#L347), [hybrid traversal cost](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/node_hybrid.cpp#L391), and [hybrid motion-model neighbors](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_smac_planner/src/node_hybrid.cpp#L834).

Nav2 supports the fifth planner mentioned in the project notes, `SmacPlannerLattice`, but it was intentionally not benchmarked here. A lattice comparison needs a specified motion-primitive set matched to the vehicle; this experiment's question was a repeatable four-plugin test. There are no State Lattice measurements in the CSV or plots.

## Results and what “best” means

Both saved 100-pair runs accepted 100 candidates after 103 attempts. The instrumented repeat records the three discarded candidates at attempt 25, 90, and 98. Each failed at `SmacHybrid` with `ComputePathToPose` error code 207 (`TIMEOUT`); the other three planners returned paths for those candidates. The action error classifies a timeout but does not distinguish elapsed planning time from hitting the configured iteration limit. The repeat confirms exactly the same endpoint coordinates and path pose counts for every planner/pair; the per-planner mean path lengths and sampled-cost summaries match. Planning-time measurements changed substantially between runs.

| Planner | Mean length (m), both runs | Mean planning time run 1 (s) | Mean planning time repeat (s) | Mean sampled cost | Mean per-path maximum cost |
| --- | ---: | ---: | ---: | ---: | ---: |
| Navfn | 48.3840 | 0.0528 | 0.0923 | 0.0737 | 23.39 |
| ThetaStar | **48.3176** | 0.0463 | 0.0502 | 0.8513 | 51.02 |
| Smac2d | 49.5825 | 0.0655 | 0.1694 | 3.0938 | 47.32 |
| SmacHybrid | 49.6092 | 0.0567 | 0.1086 | 1.1677 | 53.69 |

On this map, **ThetaStar has the shortest mean returned path**, about 0.066 m (0.14%) shorter than Navfn and 1.29 m (2.61%) shorter than SmacHybrid. That fits its line-of-sight parent shortcut on a map where many direct segments are possible. The gap versus Navfn is small. It is not proof ThetaStar is the best global planner in general.

ThetaStar reported the lowest mean planning time in the two saved runs, but that is a narrow sample on one WSL machine. Navfn nearly tied in run 1, and the other means changed noticeably between runs. Planner Server also logged missed 20 Hz expected planner frequency. Treat `planning_time` as the planner-reported compute duration for this machine and load, not end-to-end navigation time. Repeated data suggest route geometry is repeatable here while runtime is sensitive to system load/WSL scheduling. Do not claim a generally faster planner from these two timing means.

Choose by the environment's real constraint:

* Favor **ThetaStar** when short, direct paths matter and the platform can follow them without a curvature guarantee.
* Favor **Navfn** for a simple, robust 2D cost-grid baseline; configure A* if goal-directed search behavior is desired and validate path/cost effects.
* Favor **Smac2d** when its cost-aware grid search and obstacle-clearance costs are more valuable than any-angle shortcuts, and a 2D robot model is sufficient.
* Favor **SmacHybrid** when the robot's nonholonomic turning limits matter more than a small path-length/time improvement. Here its Dubins radius was an assumed 0.4 m, not verified against an actual vehicle.
* Evaluate **SmacLattice** when exact platform motion primitives and footprint are available.

The cost columns sample costmap values at returned path poses. They are not the planner's total objective function, and they should not be read as collision-risk scores by themselves. The acceptance filter also means the table compares path quality only on pairs all four planners solved; it is not a success-rate comparison.

## Separate project map-generation path

For the Terrain Nav project itself, [`tools/gen_maze.py`](../../tools/gen_maze.py) generates a seeded text maze layout such as [`maze_seed42.txt`](../../ros2_ws/src/terrain_navigation/maps/maze_seed42.txt). Unity builds a scene from the layout; the ROS project can then use simulated `/scan` with `slam_toolbox` / costmaps. That map pipeline is separate from this Nav2 PGM experiment. In this experiment, Map Server loads the fixed PGM directly; the laser-scan layer is configured but receives no simulated sensor messages.
