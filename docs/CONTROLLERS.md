# The controllers

A **planner** draws a route on the map. A **controller** follows that route: about 10 times a second it decides how fast
to drive and how fast to turn. This page explains every controller in the project.

![How each controller picks its next move](images/controllers_ideas.png)

| Name (`controller:=`) | From | Predicts moving obstacles? |
|---|---|---|
| `DWB`, `RPP`, `MPPI`, `Graceful` | Nav2 (installed with ROS 2) | No |
| `AdaptiveHybrid`, `VO_TTC`, `StopWait` | our teammate, `ros2_ws/src/team_controllers/` | Yes |
| `VFH`, `APF` | our teammate, `ros2_ws/src/team_controllers/` | No |

## Run one in Unity

```bash
source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
ros2 launch terrain_nav_bringup bringup.launch.py sim:=unity scenario:=moving planner:=Smac2D controller:=VO_TTC auto_goal:=true
```

In Unity open `Assets/Scenes/Scenario.unity`, pick the same map with **TerrainNav > Choose Map...**, press **Play**.
Without `sim:=unity` the same command uses the Python simulator.

## Watching a controller decide

`team_controllers/node.py` publishes `/team_controller/decision` at 10 Hz: the mode (`RPP`, `WAIT`, `VO`, `MPPI`; other controllers say `DRIVE`),
the reason (AdaptiveHybrid only: the mover and its closest approach), the command, the next 2 s of that command, and the movers it tracks.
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
last 2 s. A point whose 8 cm cell was occupied in at least 70 % of those scans is *fixed*; an object whose points are mostly not
fixed is *moving*. The fixed points are the walls: `walls(x, y)` is the distance to the nearest one. `tracker.py` groups the moving points
and estimates each group's speed with a Kalman filter.

```python
moving = self.walls.update(t, px, py)                       # node.py: which points are on something that moves
self.tracks = self.tracker.step(lx, ly, px[moving], py[moving], dt)
```

What they still get that a real robot would have to earn: `/odom` is exact in both simulators (no drift), and Nav2's route
(`/plan`) like every controller. Two limits of the method: a wall that was hidden behind a mover looks new for about a second
and is then taken as moving, and a mover slower than about 0.05 m/s is taken as fixed. `PurePursuit` is the floor baseline: the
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
compares the commands. It does not check what is ours: reading the sensors and telling fixed from moving points (`scan_walls.py`). The controller files themselves have not changed since this check.

## Switching while driving

Nav2's controllers can be swapped during a run (not tried here yet):

```bash
ros2 topic pub --once --qos-durability transient_local --qos-reliability reliable \
  /controller_selector std_msgs/msg/String "{data: MPPI}"
```

Set `ROS_DOMAIN_ID=44` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in that terminal first. The teammate's controllers
are chosen at launch only.
