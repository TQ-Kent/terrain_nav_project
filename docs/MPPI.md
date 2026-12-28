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

## What was measured next (27 December 2026)
**How much time each mode takes.** 12 Python trips (`course`, `moving`, `demo_6`, seeds 1-4, NavFn, AdaptiveHybrid; 2941 control cycles):

| Mode | Share of cycles | Mean speed |
|---|---|---|
| VO dodge | 50 % | 0.37 m/s |
| WAIT | 28 % | 0 m/s |
| RPP cruise | 21 % | 0.42 m/s |
| **MPPI** | **1.3 %** | 0.30 m/s |

The Unity replay of `course` seed 102 (67 s) looked the same: VO 67 %, WAIT 17 %, RPP 15 %, MPPI 1.5 %.
**So MPPI tuning cannot make AdaptiveHybrid much faster.** The time goes to VO and WAIT (the robot stands still for more than a quarter of the trip), which is where the team plan's Changes 1 and 3 aim.
MPPI work is worth doing for the freeze (safety and success rate), not for speed. Shares are from three maps, so they are a first look, not a result for all maps.

**The freeze.** In the Unity logs of seeds 102 and 104 the robot stopped at about (4.1, -1.3), heading 45-60 degrees up, 0.056 m from the lower lip of the doorway. Replaying that state with the true map:
- RPP alone stays at v = 0 there, as in Unity.
- MPPI alone does move, but along the wall away from the door (up to y = 2.5 m in 12 s), not through it. So after its 2.5 s turn RPP takes over at a new spot and may stall again.
- In Python all five `course` seeds 101-105 finish (24-40 s), and a second Unity run of seed 102 finished too (67 s, it went backwards out of the lip and through the door under VO). So the freeze depends on timing and does not happen on every run.

**A recorded freeze (28 December, Unity, `course` seed 104; it froze in 5 of 11 runs, seed 102 in 1 of 5, so it is common here).**
- The robot stops at (4.18, -1.24), heading about 40 degrees up. The door lip (4.32, -1.40) is 0.21 m from the robot's reference point; the footprint that Nav2's collision monitor uses has a radius of about 0.235 m, so the lip is inside it.
- Before that VO dodges had pushed the robot down to the lip, then RPP stalled twice and MPPI took over.
- MPPI then asks for **forward 0.43 m/s with a turn of 0.9-1.2 rad/s**, every cycle, for 20 s. The collision monitor ("approach" mode) scales the whole command down to nothing, so `/cmd_vel` stays silent and the robot does not move. Turning would be allowed, but not together with a forward speed into the lip.
- In the replay with the true map (above) MPPI moves away from the lip instead. So in Unity MPPI most likely sees a different wall picture (the lidar-built `ScanWalls`, in which a thin lip corner may be missing or labelled "moving"). **This last step is not confirmed.**
- A test that shrank the Nav2 footprint to 0.19 m did not help (seed 104 still froze at the same place), so the footprint size alone is not the cause either.

**The back-up escape did not work (tried and removed, 28 December).** AdaptiveHybrid backed up at 0.1 m/s after 1 s of "asked to move, not moving". In 10 Unity runs (`course` seeds 104 and 102, 5 each) 8 reached the goal and 2 froze (before: 6 of 11 for seed 104, 4 of 5 for seed 102; too few runs to call that better).
In both freezes the escape fired four times at the same spot (4.29, -1.18) and the robot still did not move: `/cmd_vel_nav` carried -0.1 m/s, `/cmd_vel` stayed silent. So the collision monitor blocks **every** direction there, reverse included.
Two runs had 2 contacts each (seed 102, runs 1 and 4); run 1 never used the escape, run 4 used it near the far wall, so the escape is not the cause. In the four close calls of the recorded trips the mode was VO each time, and the robot stood in the mover's lane; most VO switches came from walls wrongly tracked as movers (fixed since, see [CONTROLLERS.md](CONTROLLERS.md)). The study had 0 contacts in 20 Unity trips for this pair.

**A smaller collision-monitor zone did not work either (tried and removed, 28 December).** The zone was set to the real body (0.069 m ahead of the axle, 0.197 m behind, 0.153 m to each side) instead of the circle of about 0.235 m. Unity, `course`, NavFn:

| AdaptiveHybrid | Seed | Zone | Reached | Trips with contact |
|---|---|---|---|---|
| new version | 102 and 104 | circle | 9/10 | 1 |
| new version | 102 and 104 | body | 9/10 | 3 |
| before our changes | 104 | circle | 3/5 | 2 |
| before our changes | 104 | body | 2/5 | 3 |

In all four freezes the controller kept asking for forward speed (0.1-0.4 m/s) for most of the last 16 s and almost nothing came out of the monitor. With the body zone the robot stood 0.00 m from the wall instead of about 0.06 m. The runs with the two zones were made one after the other, not in turn, and they are few.

**What this means.** Once a wall point is inside the monitor's zone (`min_points` 6), every command is scaled to zero, whatever the size of the zone. A smaller zone only moves the freeze closer to the wall and takes away braking room in front of movers. So the monitor should stay as it is, and the controller has to keep out of its zone.

**A larger robot radius against walls made it worse (tried and removed, 28 December).** AdaptiveHybrid counts the robot as 0.17 m against walls while the monitor blocks at about 0.235 m, so 0.25 m looked right. `course`, NavFn:

| Radius against walls | Python, seeds 1-15: reached / with contact / time | Unity, seeds 102 and 104 in turn, 5 each: reached / with contact / time |
|---|---|---|
| 0.17 m (kept) | 15/15, 1, 29.8 s | **9/10**, 2, 36.4 s |
| 0.20 m | 15/15, 0, 32.2 s | not run |
| 0.25 m | 15/15, 0, 35.4 s | **5/10**, 0, 40.3 s |

All six freezes ended with the axle 0.23 m from a wall, just inside the monitor's circle, with commands going in and nothing coming out. Likely reason: with 0.25 m nearly every VO choice in a tight place counts as a collision, so VO can no longer tell a good one from a bad one.
Freezes did not show up in these Python runs, so test any further idea in Unity.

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

Because MPPI is 1.3 % of the cycles, none of these changes the trip time much, and the doorway freeze comes from driving too close to the wall (above), in every mode. These are worth doing only if a later measurement shows MPPI itself failing.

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
