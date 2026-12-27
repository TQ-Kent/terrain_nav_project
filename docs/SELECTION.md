# Choosing the pair: how we narrow down, and why

We have 4 planners and 9 controllers: 36 pairs. Testing all of them on every map many times would take about 16 hours
in Unity, and most of that time would go to pairs that other people's work (and our own first results) already show to be
poor. This page says **what we cut, what we test next, and on what evidence**, so each step can be checked.

Short version: cut only with evidence from two independent sources, screen the rest cheaply, test the survivors
against every planner, then confirm the best two or three pairs with many runs.

## 1. The question and what "suitable" means

From [idea.md](idea.md): *which planner and controller combination works best in which environment?* A pair is suitable
for our problem when, on a TurtleBot3 Waffle Pi driving in a small, cluttered room with some moving obstacles, it:

| Criterion | How it is measured | Why |
|---|---|---|
| **C1 Arrives safely** | share of *clean* trips: arrived, touched nothing, did not loop | the main purpose of the robot |
| **C2 Does not get stuck** | trips ending as stuck (standing still for 20 s) or looped | a robot that waits forever is useless, even without a collision |
| **C3 Efficient** | time to the goal on trips that arrived | secondary: only compared between pairs that are equally safe |
| **C4 Works with a real robot's limits** | tested at 0.5 m/s (a real Waffle Pi does 0.26), 1.5 rad/s, 3.5 m lidar | see section 2 |
| **C5 Fair** | the teammate's controllers are compared apart from Nav2's | they use a tracker and a wall estimate of their own; they no longer read the map or the true position (21 December 2026) |

## 2. The robot and the maps

The main spec is the TurtleBot3 Waffle Pi, which is also the model Nav2's own examples use:

| | Value | Source |
|---|---|---|
| Top speed | 0.26 m/s | [ROBOTIS e-manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/features/) |
| Top turn rate | 1.82 rad/s | same |
| Size | 281 x 306 mm | same |
| Lidar (LDS-01) | 360 beams, 0.12 to 3.5 m | [ROBOTIS LDS-01 page](https://docs.robotis.com/docs/systems/turtlebot3/more_info/lds_01/) |

For comparison, the Burger does 0.22 m/s and TurtleBot 4 0.31 m/s, so the choice of model hardly changes the speed.
**Speed decision (2026-12-21):** the study runs at the old baseline of 0.5 m/s, faster than any of these robots, to keep
trips short; the lidar and size stay as the table says. A first run at the real 0.26 m/s (Step 1 and part of Step 2,
`results/*_0.26*`) is kept but never mixed with the 0.5 m/s data. Claims must say "at 0.5 m/s". The 0.5 m/s run on the
long maps (`results/unity_speed_0.5`) is used only as extra evidence.

The maps were shortened along x (positions and wall lengths x 0.55 to 0.85) so a trip takes about 15 to 30 s at 0.5 m/s (20 to 50 s at 0.26 m/s).
Gap widths, corridor widths and obstacle sizes are unchanged, because the robot did not shrink. Moving obstacles keep
their speed *relative to the robot* (so the "fast" mover still moves 2 to 4 times faster than the robot). The old maps are
in `others/maps_before_realistic_speed/`.

**Change of 21 December 2026 (applies to everything run after it).** The study now uses only the four maps with moving obstacles
(`moving`, `course`, `arena_p6_slow`, `arena_p7_fast`), because the static maps were passed by every pair. The movers were slowed
so that the fastest equals the robot's top speed (0.5 m/s; speeds per map in `docs/STUDY_SETUP.md`). The teammate's controllers no longer read the
map or the simulator's position: they find walls and moving obstacles in the lidar (`scan_walls.py`). Trials are drawn from a
seed (movers' start and speed, goal), so controllers are compared on the same trips; the rules for that are in
[ANALYSIS_PLAN.md](ANALYSIS_PLAN.md). The Step 1 to 3 results below were made **before** this change, on the old maps and with
map-aware controllers; they are kept in `results/old_static_maps_0.5/` and are not comparable with new runs.

## 3. Evidence we use

| # | Source | What it gives | Limits |
|---|---|---|---|
| E1 | Teammate's study, `others/Algorithms-Testing-in-Different-Maps-and-Scenarios.pdf`: 5 planners x 10 controllers x 8 Unity phases = 400 runs at 0.70 m/s | full ranking of pairs, stalls and collisions per phase | one run per pair per phase; faster robot than ours; their own simulator code; not public yet |
| E2 | [TUHH paper](https://tore.tuhh.de/entities/publication/b9319407-e3ef-45f4-b658-092343b73b58) on DWB, MPPI, RPP in ROS 2 (Jackal, simulation and real) | qualitative: MPPI balanced, DWB fast but close to obstacles, RPP smooth but weak in highly dynamic scenes | I could only read the abstract-level summary, not the methods |
| E3 | [MDPI Systems 14(3):228, 2026](https://www.mdpi.com/2079-8954/14/3/228) on DWB, RPP, MPPI (Husky, Gazebo, 3 scenes, 15 runs per controller, scene and direction) | RPP shortest time, DWB fewest heading oscillations, MPPI lowest control effort | only Nav2's three controllers; no collision rate |
| E4 | [Katona, Neamah, Korondi, Sensors 2024, 24(11), 3573](https://www.mdpi.com/1424-8220/24/11/3573) review (copy in `others/`) | known weaknesses of method families: APF gets trapped in local minima | a review, not a measurement |
| E5 | Our own 0.5 m/s Unity study, Smac2D, 8 maps (`results/unity_speed_0.5`, 229 trips) | first numbers for all 9 controllers | 4 of the 9 only have 17 to 18 trips; old speed |

## 4. Step 0: what we cut before any new run

**Rule: a controller is cut only when two independent sources agree it is unsuitable.** One source can be unlucky or
tuned differently.

| Controller | Source 1 | Source 2 | Decision |
|---|---|---|---|
| **APF** | E1: deadlocks at the 0.76 m gap (0 of 5 passed); E4: APF is known to get trapped in local minima | E5: 17 trips, 9 arrived, 5 clean, **11 looped**, 8 failed (stuck at 90 s) | **cut** |
| **StopWait** | E1 uses it only as a part of AdaptiveHybrid ("StopWait for slow perpendicular crossers") and reports that it collides with the fast crosser; it is never in the top 10. (E1's other failures of StopWait are shared with RPP and Graceful, so they are not counted against it alone.) | E5: 17 trips, 12 arrived, 7 clean, 8 with contact, 5 failed. In our code it is RPP plus a stop-in-the-box rule, and AdaptiveHybrid already contains that rule | **cut** |
| DWB, RPP, MPPI | E2, E3: all three are reasonable and differ in style | E5: 23 to 26 clean of 32 each | keep |
| Graceful | no outside evidence | E5: as safe as RPP and MPPI but the slowest (39.6 s against 28 to 33 s) | keep for screening |
| VFH | E1: fastest on several maps but collides with movers | E5: 12 of 17 clean | keep for screening |
| VO_TTC | E1: top 10 (Smac2D + VO/TTC 7/8) | E5: 16 of 18 clean | keep for screening |
| AdaptiveHybrid | E1: rank 1 (8/8) | E5: 29 of 32 clean, but slowest | keep for screening |

The four-trip spot check in section 5 guards against cutting something that only fails at the old speed.

**Planners are not cut at the desk**, because how a planner and a controller fit together is one of our research goals.
E1 gives a *hypothesis* to test: NavFn, A* and Theta* plan routes that pass obstacles at 8 cm, and path followers such as
RPP and Graceful then stall (1 of 8 phases passed), while Smac2D keeps the robot centred (59 of 80 downstream runs, with
6 stalls against 25 for NavFn). Our own route comparison does *not* show it yet: on our 8 maps all four planners find a
route, of similar length (12.9 to 13.6 m) and with the same average closest gap (0.78 to 0.79 m), so any difference must
appear when the robot drives. E1 also warns that SmacHybrid planned only 3 of 8 maps on a TurtleBot3; here it planned
all 8, which is another reason to test it rather than cut it.

## 5. The funnel

| Step | What | Where | Trips |
|---|---|---|---|
| 1 Screening | 7 controllers x 8 maps x 2 trips with Smac2D | Python simulator, several runs at once | 112 |
| Spot check | each cut controller, 2 maps x 2 trips | Unity | 8 |
| 2 Planners | the finalists (at most 4) x 4 planners x about 5 maps x 4 trips | Unity | about 320 |
| 3 Confirmation | the best 2 or 3 pairs x about 5 maps x 15 trips | Unity | 150 to 225 |

**Who goes on from step 1.** The shortlist rule: the controller with the most clean trips leads; every controller whose 95 %
confidence range overlaps the leader's is tied with it; ties are ordered by mean time. At most 4 go on, in that order.
Nav2's controllers and the teammate's are ranked in separate groups (C5), then merged by clean-trip share. A
controller whose 95 % range lies entirely below the leader's is out.

**Which maps go on.** A map where all controllers do the same (all clean, or all failing) tells us nothing about the
difference between them, so it is dropped. At least one map of each kind stays: narrow gap, clutter, concave trap,
slow movers, fast movers. The effect is fewer maps with more runs each: 15 per cell in step 3, where the MDPI paper
used 15 and our goals ask for at least 10.

**Python for screening, Unity for the claims.** The two simulators agree within 5 cm in position and 1 mm in lidar
range (`tools/check_parity.py`), so Python is good enough to rule out the clearly weak. Everything that is reported as a
result is run again in Unity.

### Step 3 results at 0.5 m/s (Python simulator, 3 pairs x 6 maps x 15 trips, 2026-12-21)

All 270 trips ran (8 needed a rerun after a failed start). Data and report: `results/old_static_maps_0.5/step3_python/`. This is Python, not Unity:
the claim below holds for the Python simulator only until it is repeated in Unity. "Clean" counts loops (8 trips looped).

| Pair | Clean (of 90) | 95 % range | Mean time (s) |
|---|---|---|---|
| NavFn + VO_TTC | 76 | 76-91 % | 21.1 |
| ThetaStar + AdaptiveHybrid | 73 | 72-88 % | 30.4 |
| NavFn + MPPI | 59 | 55-75 % | 21.8 |

Trips reaching the goal without collision, by map (of 15; loops not subtracted):

| Pair | gap | dense | arena_p3_utrap | moving | course | arena_p7_fast |
|---|---|---|---|---|---|---|
| NavFn + VO_TTC | 15 | 15 | 15 | 15 | 12 | 7 |
| ThetaStar + AdaptiveHybrid | 15 | 15 | 15 | 15 | 10 | 4 |
| NavFn + MPPI | 15 | 15 | 15 | 12 | 0 | 2 |

- **What the data supports:** the two teammate-controller pairs are tied (ranges overlap) and both are cleaner than
  NavFn + MPPI; VO_TTC's lower bound (76 %) sits just above MPPI's upper bound (75 %), so that gap is borderline.
  AdaptiveHybrid is no cleaner than VO_TTC and 9 s slower, so on these maps it does not justify its extra complexity.
- **Where the difference is:** nothing separates the pairs on `gap`, `dense` and `arena_p3_utrap` (all 15/15). The
  difference is on `course` (MPPI 0/15) and the fast-mover map (best 7/15): the hard maps decide the ranking.
- **What it does not show:** that NavFn + VO_TTC is best overall. It was compared with two other pairs only; Step 2's
  other pairs overlapped it. VO_TTC read the map and true position in this run, MPPI did not (C5), so this says more about
  information than about the algorithm. Not yet run in Unity.

### Step 2 results at 0.5 m/s (Python simulator, 4 planners x 4 finalists x 6 maps x 4 trips, 2026-12-21)

All 384 trips ran (7 needed a rerun after a failed start). Data and report: `results/old_static_maps_0.5/step2_python/`. One NavFn+MPPI trip on
`moving` is recorded as failed after 0.0 s with no path (a start-up glitch, left in as a failure). Clean trips of 24 per cell:

| Planner | RPP | MPPI | VO_TTC | AdaptiveHybrid | All four |
|---|---|---|---|---|---|
| NavFn | 16 | 17 | 22 | 20 | 75/96 |
| Smac2D | 15 | 17 | 20 | 20 | 72/96 |
| SmacHybrid | 17 | 16 | 17 | 18 | 68/96 |
| ThetaStar | 13 | 16 | 20 | 21 | 70/96 |

- Every 95 % range (about 30 points wide) overlaps the leader's in every planner, so no pair is clearly better than the
  rest yet. The best figures are VO_TTC on NavFn (22/24, 74-98 %) and AdaptiveHybrid on ThetaStar (21/24).
- The planner changes little (68 to 75 of 96); the controller changes more. VO_TTC and AdaptiveHybrid are cleaner than RPP
  and MPPI on 3 of 4 planners, but AdaptiveHybrid is about 10 s slower (30 s against 19-21 s).
- E1's claim that NavFn, A* and Theta* stall path followers is **not** reproduced here: RPP is 16/24 on NavFn, against
  15/24 on Smac2D. Only ThetaStar+RPP is lower (13/24).
- By map (all 64 trips each): `gap` 64/64 and `arena_p3_utrap` 64/64 are always passed; `dense` 59, `moving` 55,
  `course` 26, `arena_p7_fast` 20. The two hard maps carry most of the differences.

### Step 1 results at 0.5 m/s (Python simulator, Smac2D, 2026-12-21): the ones used

All 112 trips ran, none failed to start; no trip looped. "Clean" = reached, no collision, no loop. Data and report:
`results/old_static_maps_0.5/step1_screen/`.

| Group | Controller | Clean | 95 % range | Mean time (s) |
|---|---|---|---|---|
| Nav2 | RPP | 11/16 | 44-86 % | 20.1 |
| Nav2 | MPPI | 11/16 | 44-86 % | 21.8 |
| Nav2 | Graceful | 10/16 | 39-82 % | 25.1 |
| Nav2 | DWB | 9/16 | 33-77 % | 22.0 |
| Teammate | VO_TTC | 14/16 | 64-97 % | 21.3 |
| Teammate | AdaptiveHybrid | 13/16 | 57-93 % | 30.4 |
| Teammate | VFH | 9/16 | 33-77 % | 19.1 |

- All ranges overlap their group's leader, so nobody is out; at most 4 go on. In the rule's order (most clean trips, then
  time) they are **VO_TTC, AdaptiveHybrid, RPP, MPPI**: the same four as at 0.26 m/s. *Waiting for your confirmation
  before step 2.*
- 2 trips per cell is a screen: ranges are about 40 points wide. It shows nobody is clearly worse, not who is best.
- Clean trips per map (7 controllers x 2 trips): `dense` 14/14, `arena_p3_utrap` 14/14, `arena_p4_gaps` 14/14,
  `gap` 12/14, `moving` 8/14, `course` 7/14, `arena_p6_slow` 7/14, `arena_p7_fast` 1/14. The three maps that all
  controllers pass tell little; `arena_p7_fast` is almost never passed. The map choice proposed below for the 0.26 m/s
  data still fits (keep one map per kind).

### Step 1 results at 0.26 m/s (Python simulator, Smac2D, 2026-12-19; kept, not redone yet at 0.5 m/s)

110 of 112 trips ran (RPP on `arena_p7_fast` and Graceful on `arena_p4_gaps` each lost trip 2 after a retry:
"no answer from Nav2"). "Clean" = reached the goal, no collision, no loop (no looped trip was found). Data and report:
`results/step1_screen_0.26/` (`report.pdf`, `runs_*.csv`).

| Group | Controller | Clean | 95 % range | Mean time (s) | Result |
|---|---|---|---|---|---|
| Nav2 | MPPI | 12/16 | 51-90 % | 37.1 | leads, goes on |
| Nav2 | RPP | 12/15 | 55-93 % | 37.2 | tied, goes on |
| Nav2 | DWB | 9/16 | 33-77 % | 38.9 | tied, goes on |
| Nav2 | Graceful | 9/15 | 36-80 % | 46.5 | tied, goes on |
| Teammate | VO_TTC | 15/16 | 72-99 % | 37.7 | leads, goes on |
| Teammate | AdaptiveHybrid | 15/16 | 72-99 % | 56.9 | tied, goes on |
| Teammate | VFH | 9/16 | 33-77 % | 35.8 | tied, goes on |

- No controller's range lies entirely below its group's leader, so the rule removes nobody. Seven are tied or leading,
  but at most 4 go to step 2. Taking them in the rule's order (most clean trips, then time) gives **VO_TTC, MPPI, RPP**
  and then **AdaptiveHybrid** (same clean trips as VO_TTC, but 19 s slower, so it ranks last of the four).
  *This list is proposed; it waits for your decision before step 2.*
- With 2 trips per cell these ranges are wide (about 35 points). Step 1 only says "nobody is clearly worse"; it cannot
  order the controllers. Step 3 does that.
- AdaptiveHybrid is as clean as VO_TTC but 51 % slower: it spends time in its WAIT state.

Clean trips per map (all controllers together, 13 to 14 trips each):

| Map | Clean | Kind | Keep? |
|---|---|---|---|
| `dense` | 14/14 | clutter | all alike, but the only clutter map: keep one |
| `arena_p3_utrap` | 14/14 | concave trap | all alike, but the only trap: keep |
| `arena_p4_gaps` | 13/13 | narrow gaps | all alike: drop (`gap` covers it) |
| `gap` | 12/14 | narrow gap | keep |
| `moving` | 9/14 | slow movers | keep |
| `arena_p6_slow` | 9/14 | slow movers | drop (`moving` covers it) |
| `course` | 7/14 | mixed | keep |
| `arena_p7_fast` | 3/13 | fast movers | keep |

Proposed maps for steps 2 and 3: `gap`, `dense`, `arena_p3_utrap`, `moving`, `arena_p7_fast`, and `course` (6, one
more than planned; drop `dense` or the trap map if time is short, since all controllers pass them).

### Spot check of the controllers cut at step 0 (Unity, Smac2D, 2 maps x 2 trips, at 0.26 m/s)

Data: `results/step1_unity_spot_0.26/`.

| Controller | `gap` | `arena_p7_fast` | Clean |
|---|---|---|---|
| APF | failed twice (stood still at 27 s, no contact) | 1 reached with a collision, 1 failed with 11 collisions | 0/4 |
| StopWait | reached twice (31 and 32 s) | failed twice (9 and 28 collisions) | 2/4 |

Both cuts stand. APF deadlocks at the narrow gap (as E1 reported); StopWait copes with the gap but not with the fast
crosser. One StopWait trip needed the automatic retry ("not ready after 180 s"). Four trips are a check against a wrong
cut, not a ranking.

## 6. What the final claim will and will not say

*Will say:* "On these maps, with a TurtleBot3 Waffle Pi in Unity, pair X had the most clean trips (with range), tied with
Y on safety and faster by Z seconds."

*Will not say:* that X is best in general. 15 trips per cell can separate large differences only (about 30 percentage
points), maps are few, and the controllers that read the map (before 21 December 2026) had an information advantage. We also never tuned
any controller for this robot, and the teammate's rules were written for 0.7 m/s (for example, "a mover counts as moving above
0.12 m/s", while our slow movers now move at 0.13 to 0.15 m/s): all use Nav2's or the teammate's default settings with the shared speed limits.

## 7. How this page stays honest

- Every number in sections 4 and 5 comes from the sources listed in section 3 or from a CSV in `results/`.
- Each step stops for review before the next starts.
- The teammate's study (E1) and controllers are not public. Get their agreement before this page, `CONTROLLERS.md` or any
  number from E1 is pushed to the public repository.
