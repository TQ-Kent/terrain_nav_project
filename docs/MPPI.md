# MPPI in AdaptiveHybrid

MPPI is the "unstuck" mode of AdaptiveHybrid. Code: [mppi.py](../ros2_ws/src/team_controllers/team_controllers/mppi.py) (35 lines).
This is the teammate's short version, not Nav2's MPPI. See [CONTROLLERS.md](CONTROLLERS.md) for the other modes.

## What it does
MPPI (model predictive path integral) tries many random command sequences, simulates each one, scores it, and averages the cheap ones.
Each call, this file:

1. Takes a carrot point 1.45 m ahead on the NavFn plan.
2. Samples **140** sequences of **11 steps x 0.2 s** (2.2 s). Speed = current speed + noise (mean +0.15, sigma 0.29 m/s, clipped to -0.15..0.5). Turn rate = current + noise (sigma 0.92 rad/s).
3. Rolls each one forward, predicting every mover's position at each step.
4. Adds up the cost per step: **580** if the gap to anything is under 0.09 m; `20 * (0.36 - gap)^2` under 0.36 m; 0.20 x distance to the carrot. At the end, 4.5 x distance to the carrot.
5. Weights each sequence by `exp(-(cost - cheapest) / 1.8)` and returns the weighted **first** command.

The random numbers are fixed (seed 42) and nothing is kept between calls (no warm start).

## When AdaptiveHybrid uses it
After **two RPP stalls in a row** (speed under 0.03 m/s, far from the goal, not turning) it hands over to MPPI for 2.5 s.
VO dodge and WAIT come first and are never overridden. So MPPI matters only when the robot is stuck, but a stuck robot is what costs the most time.

## What went wrong in the measurements
Unity, `course` seeds 102 and 104: the robot froze at the 0.80 m doorway (x = 4.42) and the benchmark's stuck rule (20 s within 0.3 m) ended the trip.
**The cause is not known.** The obvious guess, the 580 wall cost, does not hold in a clean test: with the true map, MPPI alone drives through a 0.80 m doorway in about 11 s and keeps 0.23 m from the walls (`test_mppi_doorway.py`).
In that test the circle used for the wall gap (radius 0.17 m) leaves 0.23 m at the doorway centre, far above the 0.09 m limit.
So the freeze needs something the test leaves out: walls seen only through the lidar (`ScanWalls` labels and the 2 s window), the real rectangular body at an angle (clearance about 0.056 m at the lip), or the hand-over between RPP and MPPI. Next step: log the mode, the gap values and the lidar walls during a replay of seed 102.

## Optimisations to try (hypotheses, none measured)
| # | Change | Why it should help | Risk |
|---|---|---|---|
| 1 | Walls cost less than movers in a narrow passage (for example the 580 only below 0.04 m for walls, 0.09 m for movers) | May remove the doorway freeze, if the wall cost is its cause (not shown). Same lever as Change 2 in the team plan | Brushes the wall |
| 2 | Warm start: shift last call's best sequence by one step, sample around it | Smoother, fewer samples needed | Can get stuck on an old plan |
| 3 | 500-1000 samples if one call stays under about 30 ms (the cycle is 100 ms) | Less random output | CPU |
| 4 | Reward progress (speed along the plan) | It does not crawl | May cut closer to movers |
| 5 | Penalise change of command | Less jitter | Slower turns |
| 6 | Centre the noise (the +0.15 m/s bias) and tune the 1.8 temperature | Fewer lucky samples decide the result | Needs a sweep |
| 7 | Longer carrot than 1.45 m | Sees past the doorway | Only if test (a) needs it |

Change 1 is the team plan's own Change 2 and is only worth doing once the replay above shows the wall cost is what blocks the robot. Until then the safest first test is 6 (noise and temperature), because it needs no knowledge of the cause.

## Is there a better controller for each mode?
| Mode | Alternative | Verdict |
|---|---|---|
| VO dodge | ORCA (team experiment E2) | Only pays off when other robots also react; movers here follow fixed rails. Not tested |
| WAIT | Creep forward with a timeout (team Change 1) | Likely faster, not tested |
| RPP cruise | None needed | RPP was the fastest finalist. Speed gain comes mainly from the planner (ThetaStar, team E1) |
| MPPI unstuck | This MPPI made wall-aware (1 above), or a plain "back up and turn" | Nav2's MPPI has no mover prediction and scored 50/64 (78 %) against AdaptiveHybrid's 94 %, so it is not a drop-in. Nav2's recoveries (spin, back up) cannot drive the standalone node |

## Tests
a. **Doorway unit test** (written, passes now): one 0.80 m doorway, MPPI alone with the true map, no movers; it must get through in under 20 s without touching a wall. It guards the case that works, so rerun it after every MPPI change. The failing case (lidar walls, seed 102) needs the replay and logging in (d).
b. **Team protocol** for any change to AdaptiveHybrid: Python 4 maps x seeds 1-10, then 1-30, then Unity seeds 101-110, paired by seed. Pass: 0 contacts, no drop in success, lower mean time.
c. **Report** with a per-map table (`tools/report.py`), including `course`.
d. **Logging** of mode, trigger and MPPI call time per cycle. The demo's decision topic will carry the same fields.
