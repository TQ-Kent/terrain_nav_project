# The controllers

A **planner** draws a route on the map. A **controller** follows that route: about 10 times a second it decides how fast
to drive and how fast to turn. This page explains every controller in the project.

![How each controller picks its next move](images/controllers_ideas.png)

| Name (`controller:=`) | From | Predicts moving obstacles? |
|---|---|---|
| `DWB`, `RPP`, `MPPI`, `Graceful` | Nav2 (installed with ROS 2) | No |
| `AdaptiveHybrid`, `VO_TTC`, `StopWait` | our teammate, `ros2_ws/src/team_controllers/` | Yes |
| `VFH`, `APF` | our teammate, `ros2_ws/src/team_controllers/` | No |
| `Swerve` | ours, `ros2_ws/src/team_controllers/`; not part of the study | Yes |
| `AdaptiveSwerve` | ours, `ros2_ws/src/team_controllers/`; not part of the study | Yes |

## Run one in Unity

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
ros2 launch terrain_nav_bringup bringup.launch.py sim:=unity scenario:=moving planner:=Smac2D controller:=VO_TTC auto_goal:=true
```

In Unity open `Assets/Scenes/Scenario.unity`, pick the same map with **TerrainNav > Choose Map...**, press **Play**.
Without `sim:=unity` the same command uses the Python simulator.

## Watching a controller decide

`team_controllers/node.py` publishes `/team_controller/decision` at 10 Hz: the mode (AdaptiveHybrid: `RPP`, `WAIT`, `VO`, `MPPI`; Swerve: `CRUISE`, `SWERVE`, `STOP`; other controllers say `DRIVE`),
the reason (AdaptiveHybrid: the mover and its closest approach; Swerve: how far beside the plan), the command, the next 2 s of that command (Swerve: the 4 s path it chose), the movers it tracks, which of them caused the mode, and the robot radius it uses against movers.
`ros2 topic echo /team_controller/decision` shows it; the demo (`tools/demo.sh`) draws it in Unity.

## Nav2's controllers

Their code is not in this repository. The snippets are from
[Nav2 1.3.13](https://github.com/ros-navigation/navigation2/tree/1.3.13) (Apache-2.0), shortened; our settings are in
`ros2_ws/src/terrain_navigation/config/nav2_params.yaml`. The speed limits there are replaced at launch by
`config/nav.yaml`: the old baseline of 0.5 m/s and 1.5 rad/s (a real Waffle Pi does 0.26 m/s; see [DEVELOPMENT.md](DEVELOPMENT.md#speed)).

### DWB (dynamic window)

Takes many (speed, turn) pairs the robot can reach, draws where each would lead in the next 1.7 s, and gives each a
score from several "critics": stay on the route, get nearer the goal, stay away from obstacles. The lowest score wins.

[`dwb_local_planner.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_dwb_controller/dwb_core/src/dwb_local_planner.cpp), `coreScoringAlgorithm()`:

```cpp
while (traj_generator_->hasMoreTwists()) {
  twist = traj_generator_->nextTwist();                               // one (speed, turn) pair
  traj = traj_generator_->generateTrajectory(pose, velocity, twist);  // where it leads
  dwb_msgs::msg::TrajectoryScore score = scoreTrajectory(traj, best.total);
  if (best.total < 0 || score.total < best.total) {
    best = score;
  }
}
```

Settings: `sim_time: 1.7`, `vx_samples: 20`, `vtheta_samples: 20`. **Good:** fast and direct. **Weak:** many weights to
tune; sees a moving obstacle as standing still.

### RPP (regulated pure pursuit)

Picks a point a fixed distance ahead on the route and drives the circle arc that reaches it. It slows down in sharp
curves. It does not steer around anything: it relies on the route.

[`regulated_pure_pursuit_controller.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp):

```cpp
// curvature of the circle through the robot and the point ahead (in the robot's frame)
return 2.0 * lookahead_point.y / carrot_dist2;
// ... later: slow down for the curve, then turn to match
applyConstraints(regulation_curvature, speed, cost, transformed_plan, linear_vel, x_vel_sign);
angular_vel = linear_vel * regulation_curvature;
```

Settings: `lookahead_dist: 0.6`. **Good:** simple, predictable. **Weak:** stops and waits for recoveries when its arc is
blocked.

### MPPI (model predictive path integral)

Makes 2000 slightly different command sequences around its previous plan, simulates each for 2.8 s, scores them, and
takes a weighted average: cheap ones count much more.

[`optimizer.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_mppi_controller/src/optimizer.cpp):

```cpp
generateNoisedTrajectories();                             // random variations
critic_manager_.evalTrajectoriesScores(critics_data_);    // cost of each
updateControlSequence();                                  // weighted average, inside it:
auto && exponents = xt::eval(xt::exp(-1 / settings_.temperature * costs_normalized));
auto && softmaxes = xt::eval(exponents / xt::sum(exponents, immediate));
```

Settings: `batch_size: 2000`, `time_steps: 28`, `model_dt: 0.1`, `temperature: 0.3`. **Good:** smooth. **Weak:** most
computing; its sampling settings were written for a slower robot.

### Graceful

One formula gives a smooth curve from the robot to a target point on the route, and slows down in tight curves and near
the target.

[`smooth_control_law.cpp`](https://github.com/ros-navigation/navigation2/blob/1.3.13/nav2_graceful_controller/src/smooth_control_law.cpp), `calculateRegularVelocity()`:

```cpp
double curvature = calculateCurvature(ego_coords.r, ego_coords.phi, ego_coords.delta);
double v = v_linear_max_ / (1.0 + beta_ * std::pow(fabs(curvature), lambda_));  // slower in curves
v = std::min(v_linear_max_ * (ego_coords.r / slowdown_radius_), v);             // slower near the target
double w = curvature * v;
```

Settings: `motion_target_dist: 0.6`. **Good:** gentle motion. **Weak:** slowest of Nav2's four in our test.

## The teammate's controllers

One file each in `ros2_ws/src/team_controllers/team_controllers/`. They are simplified Python versions written for the
teammate's own simulator. `node.py` connects them to ROS: Nav2 still plans the route and decides when the goal is
reached, but this node drives. Their commands pass through the same velocity smoother and collision monitor as Nav2's.
Nav2's recovery moves (spin, back up) have no effect on them.

### How they see moving obstacles

They have no map. `scan_walls.py` keeps the lidar points (in the odom frame, so the robot's own motion does not move the walls) of the
last 2 s. A point is *moving* when two things hold: its 8 cm cell was occupied in less than 70 % of those scans (it is new there), and
something shows that it arrived: an earlier beam passed through that spot, or a tracked mover is there. Everything else is *fixed*,
also a wall that was only hidden until now. Neighbouring points are judged together. The fixed points are the walls: `walls(x, y)` is the distance to the nearest one. `tracker.py` groups the moving points
and estimates each group's speed with a Kalman filter.

```python
# node.py: which points are on something that moves
moving = self.walls.update(t, px, py, (lx, ly, yaw + scan.angle_min), reach, self.tracks)
self.tracks = self.tracker.step(lx, ly, px[moving], py[moving], dt)
```

The points are placed with the robot's pose **at the time of the scan** (`pose_at` in `node.py`): the nearest `/odom` pose, moved on with its speed and turn rate.
In Unity that pose is up to 0.07 s away from the scan. Until 28 December 2026 it was used as it was, so walls seemed to move while the robot turned. The Python simulator
sends both at the same moment and never showed this. Unity, `course` seeds 102 and 104, 5 trips each, both versions in turn:

| | Before | After |
|---|---|---|
| False movers per cycle | 2.49 | 0.43 |
| ... of these faster than 0.12 m/s, so that VO or WAIT can react | 0.99 | 0.09 |
| Share of cycles in VO | 51 % | 26 % |
| Reached / trips with contact | 9/10, 0 | 10/10, 0 |
| Mean time of the trips that arrived | 26.9 s | 27.5 s |

What they still get that a real robot would have to earn: `/odom` is exact in both simulators (no drift), and Nav2's route
(`/plan`) like every controller. Two limits of the method: a mover that has only ever driven straight away from
the robot is taken as fixed (at the right place, until it turns), and so is a mover slower than about 0.05 m/s. Until 28 December 2026 every
newly seen wall counted as moving, which gave about two false movers at any time on `course`; the December study used that older rule. `PurePursuit` is the floor baseline: the
RPP steering with no obstacle slowdown at all, so it shows what the collision monitor alone achieves.

### AdaptiveHybrid (`adaptive_hybrid.py`)

![Which behaviour drives](images/controllers_hybrid.png)

Each step it first looks at the tracked obstacles, then lets one behaviour drive:

```python
if req == 'VO':
    self.mode, self.until = 'VO', t + 1.0
elif req == 'WAIT' and self.mode != 'VO':
    self.mode, self.until = 'WAIT', t + 0.3
elif t >= self.until:
    self.mode = 'RPP'
```

The behaviours are the teammate's `rpp.py`, `vo_ttc.py` and `mppi.py` (not Nav2's RPP and MPPI); WAIT is `(0, 0)`.

Three things differ from the teammate's version since 28 December 2026 (the December study used the original):

| Change | Why |
|---|---|
| The robot counts as a circle of 0.25 m against movers (was 0.17 m; walls keep 0.17 m, or doorways would close) | Its rear corners reach 0.25 m from the wheel axle |
| WAIT only if driving straight on at full speed would bring a mover ahead within 0.20 m (`driving_on_is_too_close`) | The old rule waited for every mover that would be in a wide box ahead, also one that had already passed |
| VO drives instead of RPP when a wall is closer than 0.65 m (`NARROW`) | RPP brakes for walls there and can stop in a doorway |

Together with the new moving-point rule above, in the Python simulator with NavFn (28 December 2026, same seeds before and after):

| Trips | Reached | Trips with contact | Mean time |
|---|---|---|---|
| 4 maps, seeds 1-10: before | 40/40 | 0 | 30.6 s |
| 4 maps, seeds 1-10: after | 40/40 | 1 (`course`) | 26.1 s |
| `course`, seeds 1-30: before | 30/30 | 0 | 30.0 s |
| `course`, seeds 1-30: after | 30/30 | 1 | 30.2 s |

Faster on the three open maps, equal on `course`. In both contacts VO crossed just ahead of a slow mover, the robot stood still beside its lane
and the mover touched its rear. **Not solved**, and too few trips to say whether it is more or less common than before.

In Unity, both versions in turn on the same day (`course` seeds 102 and 104, 5 times each, chosen because they had failed before; `demo_6` seeds 1-5):

| Trips | Reached | Trips with contact | Mean time of the trips that arrived |
|---|---|---|---|
| `course`: before | 8/10 | 3 | 43.5 s |
| `course`: after | 9/10 | 1 | 26.0 s |
| `demo_6`: before | 5/5 | 0 | 19.1 s |
| `demo_6`: after | 5/5 | 0 | 14.7 s |

**Final check: Unity, `course`, seeds 101-110** (28 December 2026), before all changes of that day (`074f15f`) and after them, including the pose fix above (`9b84ab3`), in turn:

| | Before | After |
|---|---|---|
| Reached | 7/10 | 10/10 |
| Trips with contact | 0 | 0 |
| Mean time of the trips that arrived | 34.8 s | 25.4 s |
| Mean time, the 7 seeds where both arrived | 34.8 s | 25.6 s |
| Standing still per trip | 8.6 s | 1.1 s |

All three failed trips were the doorway freeze ([MPPI.md](MPPI.md)). With the pose fix it has not happened in 20 Unity trips on `course`. That is no proof that it is gone, and 0 contacts in 20 trips
still allows a true rate of up to about 14 % (95 % limit).

**Good:** most clean trips with movers in our test. **Weak:** slowest.

### VO / TTC (`vo_ttc.py`)

Like DWB, but each arc is checked against where movers **will be**. A collision within 2.6 s costs a lot, more the
sooner it is. It may reverse.

```python
cost = (2.4 * np.hypot(gx - rx, gy - ry)                          # get closer to the route
        + np.where(ttc < 2.6, 90.0 / np.maximum(0.1, ttc), 0.0)   # do not hit anything soon
        + np.where(md < 0.30, 3.8 * (0.30 - md), 0.0)             # keep some room
        - 0.52 * vs)                                              # prefer driving forward
```

### StopWait (`stop_wait.py`)

RPP, plus: stop if any tracked obstacle will be in a box ahead within 2.5 s.

```python
if -0.25 <= ahead <= 2.3 and abs(side) <= tr.r + R_ROB + 0.35:
    return 0.0, 0.0
```

**Weak:** an obstacle coming head-on hits a robot that is standing still.

### VFH+ (`vfh.py`)

Checks 72 directions for how far they are free, and takes the free one that points best towards the route.

```python
scores = np.where(valid, 2.0 * to_goal + 0.4 * to_turn - 0.6 * free, 1e9)
best = int(np.argmin(scores))
```

### APF, potential field (`apf.py`)

The route pulls, walls and obstacles push; the robot drives along the sum.

```python
if math.hypot(fx, fy) < 0.08:     # pull and push cancel: the robot stops
    return 0.0, 0.0
```

**Weak:** that line is the classic trap, for example in front of a narrow gap.

## Swerve: one smooth curve (`swerve.py`)

AdaptiveHybrid is jerky for three reasons: VO picks one command from a coarse grid ten times a second and forgets the last one, WAIT and RPP can stop the robot
dead, and each change of mode is a jump. Swerve has no separate behaviours. Ten times a second it:

1. makes 150 tries: 15 lines beside Nav2's plan (up to 1.5 m left or right) x 5 speeds x 2 ways to turn towards the line (gentle, sharp);
2. simulates each one 4 s ahead, with limits on how fast speed and turn may change, and with every mover where it will be by then;
3. adds up what each one costs and sends the first command of the cheapest:

```python
danger = np.where(room < TOO_CLOSE, 25.0 + 100.0 * np.maximum(0.0, TOO_CLOSE - room),   # a hit
                  np.where(room < COMFORT, 6.0 * (COMFORT - room) ** 2, 0.0))           # close
cost += danger / (1.0 + 0.4 * later)                 # the further ahead, the less certain
cost += 0.4 * np.abs(dw) + 0.05 * np.abs(w) * dt     # a change of turn: this makes it smooth
cost += 2.5 * (s[-1] - s[nearest(line, x, y)])       # what is left of the route
```

There is no WAIT. Speed 0 is one of the tries, so it stops only when that is cheaper than every way around, and standing still gets dearer with time. Movers get a radius of 0.30 m plus 0.08 m, because the
collision monitor stops the robot when one comes within about 0.235 m. **Weak:** it assumes that movers keep their speed and direction, so one that turns back at
the end of its rail can surprise it. One step takes about 11 ms (AdaptiveHybrid 1 ms); the cycle is 100 ms.

**Dodging too late (fixed for a mover in plain sight, 28 December 2026).** In a recorded Unity trip Swerve began to dodge an oncoming mover to the right in time. 0.4 s later Nav2 planned again, around the mover on the left, because it treats a mover as a fixed obstacle.
Swerve measures its tries from Nav2's route, so it changed sides, braked, and changed back a second later. Now:
- `choose_route` keeps the old route when the new one passes a mover within 3 m on the other side than the dodge that has begun (not when a wall blocks the old route or the goal changes);
- `KEEP_PATH` makes a path that differs from the last chosen one cost a little more.

Always keeping the old route near movers was tried too: much worse for hidden movers (contacts in 21 of 30 cases instead of 3).

**A mover that appears late (better, not solved).** When an oncoming mover passed behind a crossing one, the tracker saw both as one object with a wrong speed for up to 2 s.
- `split_at_hollows` in `tracker.py` cuts a group of lidar points where it has a hollow: a round object bulges towards the lidar, two side by side leave a hollow between them. Only Swerve uses it (`split_movers`); the teammate's controllers keep the original tracker.
- The sharp paths may change their turn three times as fast (`EMERGENCY_TURN_CHANGE`) and cost 0.5 extra, so the gentle ones win whenever they are good enough.

Offline simulation, seeds not used for tuning. "First fix" is the tracker split and the sharp paths, "both" adds the choice of side:

| Case | Version | Trips | With contact | Median smallest gap | Turn per metre |
|---|---|---|---|---|---|
| oncoming mover in plain sight, plan changes sides | first fix | 25 | 1 | 0.28 m | 0.92 |
| | both | 25 | 0 | 0.49 m | 0.65 |
| oncoming mover hidden until 1.3-2.3 m away | before | 40 | 19 | 0.02 m | 0.94 |
| | first fix | 40 | 14 | 0.09 m | 1.15 |
| the same, 25 of those trips | first fix | 25 | 8 | 0.10 m | 1.10 |
| | both | 25 | 9 | 0.21 m | 1.02 |
| `demo_10`, `demo_dense`, `course`, plan changes sides | first fix | 27 (25 reached) | 2 | - | - |
| | both | 27 (27 reached) | 3 | - | - |

**Swerve against AdaptiveHybrid**, NavFn, the same trips for both, Swerve *before* the two changes above:

| | Trips | Reached | With contact | Time | Standing still | Turn change (rad/s per s) |
|---|---|---|---|---|---|---|
| Unity: AdaptiveHybrid | 15 | 15 | 2 | 27.2 s | 2.0 s | 0.67 |
| Unity: Swerve | 15 | 15 | 2 | 26.5 s | 1.1 s | 0.56 |
| Python: AdaptiveHybrid | 30 | 29 | 3 | 31.8 s | 4.1 s | 0.45 |
| Python: Swerve | 30 | 30 | 3 | 27.7 s | 0.9 s | 0.38 |

Swerve is smoother and stands still less. It is not shown to be safer: the contacts are equal, and few.

**After both changes**, Unity, `demo_10` and `demo_dense`, seeds 1-5 each, the same 10 trips for every row:

| | Reached | With contact | Time | Standing still | Turn per metre |
|---|---|---|---|---|---|
| AdaptiveHybrid | 10 | 1 | 28.3 s | 2.4 s | 1.87 |
| Swerve, before | 10 | 2 | 28.5 s | 1.3 s | 1.35 |
| Swerve, first fix only | 9 | 4 | 27.5 s | 3.4 s | 1.55 |
| **Swerve, both** | **10** | **0** | **25.3 s** | **0.4 s** | **1.20** |

On `course` (doorway, Unity, seeds 1-5) nothing changed for the worse: 5 of 5 reached, 0 contacts, 22.5 s (before: 5, 0, 22.4 s; AdaptiveHybrid: 5, 1, 25.2 s).

Ten trips are few, and the problem was found on some of these same trips, so this shows that the late dodge is gone, not that Swerve is safe. Still open: a mover hidden until the last moment. One that turns back at the end of its rail beside the goal: improved, see below.

## AdaptiveSwerve: both together (`adaptive_swerve.py`)

AdaptiveHybrid's choice of mode, but where it would dodge (VO) or stand still (WAIT), Swerve drives. RPP still follows the free route and MPPI still gets the robot unstuck.
When another mode has driven in between, Swerve starts from the robot's real speed. The demo shows its turns as mode VO.

Offline simulation, new seeds 421-440 (cases) and 421-427 (maps), trips with contact:

| | Mover in plain sight (20) | Hidden mover (20) | `demo_10`, `demo_dense`, `course` (21) | Turn per metre on the maps | Standing still on the maps |
|---|---|---|---|---|---|
| AdaptiveHybrid | 2 | 0 | 2 | 1.98 | 4.0 s |
| Swerve | 0 | 4 | 0 (20 reached) | 1.05 | 2.2 s |
| Swerve instead of VO only, WAIT kept | 0 | 0 | 0 | 1.50 | 2.8 s |
| **AdaptiveSwerve** | 0 | 0 | 0 (20 reached) | 1.60 | 2.7 s |

Swerve with MPPI as a rescue when it stands still was tried too and brought nothing (18 map trips: as many reached and touched as Swerve alone).

**Unity says otherwise.** The same 15 trips for each (`demo_dense`, `demo_10`, `course`, seeds 1-5):

| | Reached | With contact | Time | Standing still | Turn per metre |
|---|---|---|---|---|---|
| AdaptiveHybrid | 15 | 2 | 27.2 s | 2.0 s | 1.73 |
| **Swerve** | 15 | 0 | 24.3 s | 0.5 s | 1.22 |
| AdaptiveSwerve | 14 | 0 | 27.9 s | 2.3 s | 1.73 |
| Swerve, planner without a map (`map:=false`) | 15 | 0 | 28.8 s | 0.8 s | 1.40 |

So the combination touched nothing, but was no smoother or faster than AdaptiveHybrid: Swerve alone is the better choice so far.
Without a map Swerve still arrived every time, with a longer way (11.9 m instead of 10.6 m) because the planner first has to see the walls.

**Standing still for ever (fixed after these runs).** The trip that AdaptiveSwerve did not finish stood 0.34 m from the nearest wall in front of the doorway of `course`: standing still was the cheapest try, and nothing changed. Swerve alone does the same from that spot.
`IMPATIENCE` now makes standing still dearer the longer it lasts. Offline, from 6 starting points around that spot, Swerve reached the goal from 6 (before: 2); 70 other trips came out the same.

With `IMPATIENCE`, the same 15 Unity trips again: 15 reached, 1 with contact (`demo_10` seed 4: the robot stood 0.4 m from the goal and a mover crossed the goal), 26.1 s, 0.8 s standing still, turn per metre 1.32.
So over all Unity trips of the current dodge Swerve touched something in 1 of 30 with a map (15 before and 15 after `IMPATIENCE`) and in 0 of 15 without one.

**A mover that crosses the goal (improved, 29 December 2026).** Every try used to bend back to the route 1.5 m before the goal, so near the goal Swerve could hardly step aside. Now:

- The tries bend back only in the last 0.6 m.
- Within 2 m of the goal (`GOAL_NEAR`), the straight way back to it counts as well. Beside or behind the goal "what is left of the route" is 0. With the first change alone, the robot dodged past the goal into the gap before the outer wall and got stuck there (Unity: 14 of 15 reached, 1 with contact).

Offline, the version before against this one. The 2 m were chosen on the first trips; the fresh ones were run once, afterwards:

| | Trips | With contact, before | With contact, now | Time, before | Time, now |
|---|---|---|---|---|---|
| Mover at the goal | 56 | 7 | 0 | 10.7 s | 12.0 s |
| Mover at the goal, fresh | 56 | 6 | 2 | 10.7 s | 12.4 s |
| Three maps | 60 | 4 | 2 | 26.2 s | 28.0 s |
| Three maps, fresh | 60 | 2 | 3 | 25.4 s | 26.6 s |

All of them reached the goal. So it helps at the goal, makes no clear difference elsewhere, and costs a little more than 1 s per trip.
Unity, the same 15 trips: 15 reached, 0 with contact, 27.1 s, 0.3 s standing still, turn per metre 1.32. `demo_10` seed 4, repeated 4 times with each version, was clean every time with both: the contact there is rare, so Unity does not prove the gain.

Python simulator, seeds 1-10 on the same three maps (before the change at the goal):

| | Trips | Reached | With contact | Time | Way |
|---|---|---|---|---|---|
| Swerve with a map | 30 | 29 | 2 | 25.3 s | 10.6 m |
| Swerve without a map | 29 (one never started) | 29 | 1 | 27.1 s | 11.3 m |
| AdaptiveHybrid without a map | 30 | 29 | 3 | 33.0 s | 11.1 m |

## What has been measured

**Old study, not the current setup.** Unity, Smac2D planner, 8 old maps, 4 trips each (2026-12-14), 0.5 m/s, with the old map-aware version of the teammate's controllers. The current results are in [SELECTION.md](SELECTION.md). A clean trip arrived without touching anything.

| Controller | Clean, fixed maps | Clean, moving maps | Average time, fixed maps |
|---|---|---|---|
| AdaptiveHybrid | 16/16 | 13/16 | 44.0 s |
| DWB | 16/16 | 10/16 | 26.5 s |
| RPP | 16/16 | 7/16 | 27.0 s |
| MPPI | 16/16 | 7/16 | 28.3 s |
| Graceful | 16/16 | 7/16 | 34.0 s |

This is too few trips to prove one is safer than another. `VO_TTC`, `StopWait`, `VFH` and `APF` have **not** been
measured here yet; each has only been driven once to check that it runs.

## Are the teammate's controllers copied correctly?

```bash
python3 tools/check_against_teammate.py
```

It runs the teammate's code (from their files in `others/`, not in git) and ours on the same 1500 random situations and
compares the commands. It does not check what is ours: reading the sensors and telling fixed from moving points (`scan_walls.py`). For AdaptiveHybrid it
switches our three changes (above) off first; everything else must still be the teammate's code.

## Switching while driving

Nav2's controllers can be swapped during a run (not tried here yet):

```bash
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /controller_selector std_msgs/msg/String "{data: MPPI}"
```

Set `ROS_DOMAIN_ID=44` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in that terminal first. The teammate's controllers
are chosen at launch only.
