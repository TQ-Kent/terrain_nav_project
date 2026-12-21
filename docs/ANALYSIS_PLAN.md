# Analysis plan (written before the new study is run)

What counts, how the pairs are compared, how many trips, and which trips are used for what. Changing any of this after seeing
results has to be written down here, with the reason.

## What is measured

- **Clean trip** (the main outcome): the robot reached the goal, never touched anything and did not loop (`make_report.py`).
- Also reported, never used to pick a winner: time to the goal on trips that arrived, closest distance to an obstacle, collisions
  per trip, time stopped.
- **Solvable trip:** a way through exists for a robot that may wait (`scenario.solvable`). The study is built from solvable trips
  (an unsolvable draw is replaced); `solvable` is stored per trip, so the report can be filtered on it.

## The trips

- The trial number is the seed. For one map and one seed, every planner and controller meets the same trip: the movers' start
  points and speeds (0.85 to 1.15 of the map's value, never above 0.5 m/s) and the goal (up to 0.3 m sideways) come from
  `random.Random(seed)` (`benchmark.trial_world`).
- The robot starts at the same pose on every trip. Two controllers are compared **on the same trips** (a paired comparison).
- Maps: `moving`, `course`, `arena_p6_slow`, `arena_p7_fast`. All have moving obstacles; the fastest moves at the robot's top speed.

## The comparison

- Per planner, for every pair of controllers A and B: on the trips both drove, count the trips where only A was clean and the
  trips where only B was clean. The exact two-sided test (McNemar) says whether that split is more lopsided than chance.
  p-values in one table are Holm-corrected (`make_report.paired`).
- Time is compared only on trips where both arrived: the mean of (time A - time B).
- 95 % ranges on single clean-trip shares (Wilson) are for reading a table, not for ranking: they ignore that the trips are shared.
- Pairs of planner + controller are compared the same way (the same trips, one row per pair).
- PurePursuit (blind pursuit behind the collision monitor) is the floor: a controller that does not beat it on these maps
  is not avoiding anything.

## How many trips

`python3 tools/power.py` prints the smallest difference the paired test finds with 80 % power at p < 0.05 (before Holm):

| Trips | outcomes differ on 20 % | 30 % | 40 % |
|---|---|---|---|
| 30 | not found | 28 points | 33 points |
| 60 | 17 | 21 | 24 |
| 120 | 12 | 15 | 17 |

So: **30 trips per map and cell, 4 maps = 120 paired trips per pair of controllers**, which finds a difference of about 15 points
when the outcomes differ on 30 % of the trips. A smaller difference is reported as "not shown", never as "equal".

## Which seeds are used for what

| Seeds | Used for |
|---|---|
| 1 to 10 | tuning the maps, debugging, load checks. Never reported. |
| 11 to 40 | screening and choosing finalists (Python). |
| 101 to 130 | the final confirmation of the chosen pairs (Unity). Run once; not looked at before. |

## Tuning

Every controller keeps its own defaults (Nav2's, and the teammate's, which were written for 0.7 m/s). Nothing is tuned for this
robot; that is stated as a limit wherever a result is quoted.

## Checks before a result is trusted

- Machine load: the Python simulator runs on the wall clock, so the same 20 trips run on 1 part and on 3 must agree
  (`docs/DEVELOPMENT.md`, "Check the load"). 
- No trip lost: `tools/run_shards.sh` retries; the number of rows must equal the number of planned trips.
- Python results are confirmed in Unity before a "best pair" is claimed.

## The budgeted final run (21 December 2026)

Sized to about 2 h in Python and 1 h in Unity, so it is small. Seeds 11 to 14 in Python, 101 to 105 in Unity, on the four study maps.

1. **Step A:** NavFn with DWB, RPP, MPPI, Graceful, AdaptiveHybrid, VO_TTC, VFH and PurePursuit: 128 trips.
2. **Step B:** the three best controllers of step A (most clean trips, ties by time; PurePursuit is a floor and is never chosen) with Smac2D, SmacHybrid and ThetaStar: 144 trips.
3. **Unity:** the three best pairs from Python, 5 fresh seeds on each map: 60 trips.

A pair is called **best** only if its share of clean trips is at least 15 points above the runner-up's in Python and the order
is the same in Unity. It need not be significantly better (that needs many more trips). If no pair has that gap, all pairs
within 15 points of the top are proposed together. "No luck" means no failure on any trip, in both simulators.

Limit: 16 trips per pair in Python and 20 in Unity only show that the failure rate is probably below 3/n (rule of three,
about 19 % and 15 %). More seeds (11 to 40, 101 to 130) can be added by running the same command again.
