# Arena study: our earlier offline results, checked in Nav2

A study of ours ran 400 trials in a custom Python simulator, not in Nav2 or in Unity Play mode. Its 8 maps are rebuilt
here as `arena_p1_open` to `arena_p8_gauntlet` (positions measured from the report's figures: close, not exact).

**Status (13 December 2026): partial.** The batch was stopped after 75 of 288 runs. Only the `NavFn` planner is
covered. `Smac2D` against `NavFn`, which is the study's main claim, is **not yet tested**.

**Map change (19 December 2026):** `arena_p3_utrap`, `arena_p4_gaps`, `arena_p6_slow` and `arena_p7_fast` were shortened
to 0.6 of their length along x (gaps and obstacle sizes unchanged) and their movers slowed to 0.71 of their speed (0.5 m/s robot
instead of 0.7).

**Mover speeds (21 December 2026):** the study keeps only the maps with movers, and the movers were slowed again so that the fastest
equals the robot's top speed: `arena_p7_fast` 0.3 / 0.5 / 0.3 m/s, `arena_p6_slow` 0.12 / 0.15 / 0.12 m/s (`moving` and `course`: 0.2 and
0.15 m/s). The older files are in `others/maps_before_slow_movers/`. The results below used the old maps, kept in `others/maps_before_realistic_speed/`.

## What was run

Speed 0.7 m/s, safety margin 1.0 m and robot radius 0.24 m, as in the study. Python simulator, `NavFn` planner (A*),
up to 3 runs for each map with `RPP`, `Graceful` and `DWB`; `MPPI` got only 5 runs, on maps 1 to 3.

A run is **clean** if the robot reached the goal without touching anything.

## Clean runs per map (NavFn)

| Map | RPP | Graceful | DWB |
|---|---|---|---|
| 1 open field | 3/3 | 3/3 | 3/3 |
| 2 crates and unmapped poles | 3/3 | 3/3 | 2/2 |
| 3 U-shaped trap | 3/3 | 3/3 | 3/3 |
| 4 narrow gaps | 3/3 | 3/3 | 3/3 |
| 5 clutter | 3/3 | 3/3 | 3/3 |
| 6 slow movers | 2/3 | 1/3 | 0/2 |
| 7 fast movers | 0/3 | 0/3 | 0/3 |
| 8 everything combined | 1/3 | 0/3 | 0/3 |

All 75 runs reached the goal. Every failure was a collision with a moving obstacle.

## The study's claims

| Claim | Our result |
|---|---|
| `NavFn` with `RPP` or `Graceful` stalls on corners and passes only map 1 | **Not seen.** No stalls; both were clean on maps 1 to 5 |
| Path followers stall on poles that are not in the map | **Not seen.** 6 of 6 clean for `RPP` and `Graceful` on map 2 |
| A U-shaped trap needs a global planner | **Consistent**: clean with `NavFn` (we did not try without a planner) |
| Fast movers are the hardest | **Agrees**: no clean run on map 7 |
| `Smac2D` is much better than `NavFn` | Not tested |

A likely reason for the first two: Nav2 plans the route again every second and adds what the lidar sees to the planner's
map. The study's report suggests its path followers did not replan. We have not confirmed this.

The narrow gaps were passed, but with about 3 Nav2 recoveries per run (27 in 9 runs) and 0.17 m to spare.

## Cautions

- Movers start when the robot does, so repeated runs see almost the same motion. 3 runs are not 3 independent tests.
- A collision counts even if the mover ran into a robot that had stopped. We have not separated the two cases.
- 5 runs did not start ("no answer from Nav2"), all with `NavFn`. The cause is not known. They are not counted.

## Unity

Spot checks only, one run each. They match Python.

| Maps | Planner + controller | Result |
|---|---|---|
| 1 to 5 | `Smac2D` + `MPPI` | clean |
| 6 to 8 | `Smac2D` + `MPPI` | reached, with collisions |
| 4 | `NavFn` + `RPP` | clean, 0.21 m to spare |

The full Unity batch has not been run.

## Run it

```bash
MAPS="arena_p1_open arena_p2_sparse arena_p3_utrap arena_p4_gaps arena_p5_clutter arena_p6_slow arena_p7_fast arena_p8_gauntlet"
python3 tools/benchmark.py --planner Smac2D ThetaStar --controller RPP Graceful DWB MPPI --scenario $MAPS --trials 3 \
  --timeout 120 --set speed.max_linear=0.7,costmap.inflation_radius=1.0,costmap.robot_radius=0.24 --out results/arena_python.csv
python3 tools/report.py results/arena_python.csv
```

That adds the two missing planners (192 runs, about 2 hours). Add `--sim unity --trials 1` with another `--out` for
Unity, with the editor closed.
