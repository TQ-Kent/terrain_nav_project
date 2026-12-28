#!/usr/bin/env python3
"""Drive one goal per run and score it. One CSV row per run.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/benchmark.py                                     # everything: 16 pairs x 9 scenarios x 10 (~a day)
    python3 tools/benchmark.py --planner Smac2D --controller RPP DWB --scenario gap wall --trials 3
    python3 tools/benchmark.py --rviz ...                          # watch the runs
    python3 tools/benchmark.py --adaptive --out results/adaptive.csv ...
    python3 tools/benchmark.py --sim unity ...                     # Unity editor closed (or add --editor)

Trip number n starts the moving obstacles at another point of their tracks, the same for every algorithm. Trips already
in the CSV are skipped, so the same command resumes an interrupted run. Each trip's path is saved in paths/ beside it.

Scores come from the true robot pose (/odom) and the scenario file, so both simulators are judged by the same code.
Then: python3 tools/report.py
"""
import argparse
import csv
import glob
import itertools
import json
import math
import os
import random
import shutil
import signal
import subprocess
import time

import sims  # sets the ROS environment: import before rclpy

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

from terrain_nav_bringup import nav_config, scenario

PLANNERS = ['NavFn', 'Smac2D', 'SmacHybrid', 'ThetaStar']
CONTROLLERS = ['DWB', 'RPP', 'MPPI', 'Graceful']
SCENARIO_DIR = os.path.join(sims.ROOT, 'ros2_ws/src/terrain_nav_bringup/scenarios')
STUDY_MAPS = ['moving', 'course', 'arena_p6_slow', 'arena_p7_fast']   # the maps of the study; the others stay for tests and demos
SCENARIOS = sorted(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(SCENARIO_DIR, '*.json')))
FIELDS = ['sim', 'planner', 'controller', 'scenario', 'trial', 'reached', 'time_s', 'path_m', 'min_clearance_m',
          'collisions', 'recoveries', 'planning_ms', 'variant', 'avg_speed', 'near_pct', 'stopped_s', 'accel',
          'turn_accel', 'seed', 'solvable', 'wall_s']
TOUCH = 0.005    # m: closer than this is a collision
NEAR = 0.10      # m: closer than this counts as near_pct
STOPPED = 0.02   # m/s: slower than this counts as stopped_s
STUCK_TIME = 20.0  # s: a trip ends as failed when the robot stayed this long within STUCK_DIST of one spot;
MOVER_MAX = 0.5    # m/s: no mover is faster than the robot
GOAL_JITTER = 0.3  # m: how far a trip's goal may move sideways
STUCK_DIST = 0.3   # m  no trip that arrived in the 0.5 m/s study had such a pause (smallest movement: 0.85 m)


class Score:
    """Follows the true pose: path, clearance, collisions and how smoothly the robot drove."""

    def __init__(self, world):
        self.world = world
        self.last = self.moving_since = self.t = None
        self.touching = False
        self.reset()

    def reset(self):
        """Forget what happened before the goal was accepted."""
        self.path = self.seconds = self.near = self.stopped = self.dv = self.dw = 0.0
        self.clearance = math.inf
        self.collisions = 0
        self.trace = []

    def add(self, t, x, y, yaw, v=0.0, w=0.0):
        self.t = t
        dt = 0.0
        if self.last:
            last_t, last_x, last_y, last_v, last_w = self.last
            dt = t - last_t
            self.path += math.hypot(x - last_x, y - last_y)
            self.dv += abs(v - last_v)
            self.dw += abs(w - last_w)
        self.last = (t, x, y, v, w)
        if self.moving_since is None and math.hypot(x, y) > scenario.MOVE_THRESHOLD:
            self.moving_since = t
        gap = scenario.clearance(self.world, 0.0 if self.moving_since is None else t - self.moving_since, x, y, yaw)
        self.clearance = min(self.clearance, gap)
        if gap <= TOUCH and not self.touching:
            self.collisions += 1
        self.touching = gap <= TOUCH
        self.seconds += dt
        self.near += dt if gap < NEAR else 0.0
        self.stopped += dt if abs(v) < STOPPED else 0.0
        self.trace.append((round(t, 3), round(x, 3), round(y, 3), round(yaw, 3), round(v, 3), round(gap, 3)))

    def results(self):
        s = max(self.seconds, 1e-9)
        return {'path_m': round(self.path, 2), 'min_clearance_m': round(self.clearance, 3),
                'collisions': self.collisions, 'avg_speed': round(self.path / s, 3),
                'near_pct': round(100 * self.near / s, 1), 'stopped_s': round(self.stopped, 1),
                'accel': round(self.dv / s, 3), 'turn_accel': round(self.dw / s, 3)}


def trial_world(world, trial, directory, name):
    """The map for this trip as a copy: its movers start elsewhere and at another speed, and the goal moves a little.

    The trial number is the seed, so every planner and controller meets the same trip. Redrawn (up to 20 times) when
    no way through exists. Returns (path of the copy, whether a way through exists)."""
    for attempt in range(20):
        rng = random.Random(trial * 100 + attempt)
        movers = []
        for m in world['movers']:
            speed = min(MOVER_MAX, round(m['speed'] * rng.uniform(0.85, 1.15), 3))
            lap = 2 * math.hypot(m['x1'] - m['x0'], m['y1'] - m['y0']) / speed
            movers.append(dict(m, speed=speed, t0=round(rng.uniform(0.0, lap), 2)))
        goal = dict(world['goal'])
        for _ in range(10):    # a goal the robot can stand on: at least 0.35 m from every wall
            y = round(world['goal']['y'] + rng.uniform(-GOAL_JITTER, GOAL_JITTER), 2)
            if scenario.distance_to_obstacles(dict(world, movers=[]), 0.0, goal['x'], y) > 0.35:
                goal['y'] = y
                break
        trip = dict(world, movers=movers, goal=goal)
        ok = scenario.solvable(trip)
        if ok:
            break
    path = os.path.join(directory, f'trip{trial}', name + '.json')
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(trip, f)
    return path, ok


def keep_log(out_dir, name):
    """Save the launch log of a trip that could not be run: the next launch overwrites it, and it holds the cause."""
    if os.path.exists(sims.LAUNCH_LOG):
        os.makedirs(os.path.join(out_dir, 'failed'), exist_ok=True)
        shutil.copy(sims.LAUNCH_LOG, os.path.join(out_dir, 'failed', name + '.log'))


def stuck(trace):
    """True when, for the last STUCK_TIME seconds, the robot never went further than STUCK_DIST from where it was."""
    if not trace or trace[-1][0] - trace[0][0] < STUCK_TIME:
        return False
    t = trace[-1][0]
    window = [p for p in trace if p[0] >= t - STUCK_TIME]
    return all(math.hypot(p[1] - window[0][1], p[2] - window[0][2]) < STUCK_DIST for p in window)


def check_nav2_alive():
    with open(sims.LAUNCH_LOG, errors='replace') as f:
        died = [line.strip()[:120] for line in f if 'process has died' in line and 'rviz' not in line]
    if died:
        raise RuntimeError(f'a Nav2 program crashed: {died[0]}')


def wait(node, future, running, seconds):
    end = time.time() + seconds
    while not future.done():
        if time.time() > end:
            raise TimeoutError('no answer from Nav2')
        running.check()
        rclpy.spin_once(node, timeout_sec=0.1)
    return future.result()


def one_run(sim, planner, controller, name, trial, timeout, editor, extra, out_dir):
    path, solvable = trial_world(scenario.load(os.path.join(SCENARIO_DIR, name + '.json')), trial,
                                 os.path.join(out_dir, 'maps'), name)
    world = scenario.load(path)
    score = Score(world)
    node = rclpy.create_node('benchmark')

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        score.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw,
                  m.twist.twist.linear.x, m.twist.twist.angular.z)

    node.create_subscription(Odometry, '/odom', on_odom, 50)
    plan = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    drive = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    last = node.create_client(GetState, '/collision_monitor/get_state')   # the last Nav2 program the launch activates
    row = {'sim': sim, 'planner': planner, 'controller': controller, 'scenario': name, 'reached': 0,
           'seed': trial, 'solvable': int(solvable)}
    try:
        with sims.Running(sim, path, editor=editor,
                          planner=planner, controller=controller, **extra) as running:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = float(world['goal']['x'])
            goal.pose.pose.position.y = float(world['goal']['y'])
            goal.pose.pose.orientation.w = 1.0

            # ready when the simulator is publishing and Nav2 can plan to the goal
            end = time.time() + 180
            planning_ms = None
            settled = False
            while planning_ms is None:
                if time.time() > end:
                    raise TimeoutError('simulator or Nav2 not ready after 180 s')
                running.check()
                rclpy.spin_once(node, timeout_sec=0.5)
                if score.t is None or not plan.server_is_ready() or not drive.server_is_ready() or not last.service_is_ready():
                    continue
                try:    # a slow answer while Nav2 is still starting is not a failure: ask again until the 180 s are up
                    if wait(node, last.call_async(GetState.Request()), running, 5).current_state.id != State.PRIMARY_STATE_ACTIVE:
                        continue    # a goal sent before the collision monitor is active leaves the robot standing for 10 s
                    if sim == 'unity' and not settled:
                        # shortcut: fixed wait; in Unity the collision monitor stays "invalid source" ~12 s after Nav2 is
                        # active. Before the first plan: the teammate's controllers start driving as soon as /plan exists
                        end = time.time() + 15
                        while time.time() < end:
                            rclpy.spin_once(node, timeout_sec=0.5)
                        settled = True
                    request = ComputePathToPose.Goal(goal=goal.pose, planner_id='GridBased', use_start=False)
                    asked = time.time()
                    handle = wait(node, plan.send_goal_async(request), running, 10)
                    if handle.accepted:
                        answer = wait(node, handle.get_result_async(), running, 20)
                        if answer.status == GoalStatus.STATUS_SUCCEEDED:
                            # real-clock round trip: Nav2's own figure is in simulated time, too coarse (reads 0)
                            planning_ms = round((time.time() - asked) * 1000, 1)
                except TimeoutError:
                    continue
                if planning_ms is None:
                    time.sleep(1)
            row['planning_ms'] = planning_ms

            recoveries = [0]

            def feedback(m):
                recoveries[0] = m.feedback.number_of_recoveries

            end = time.time() + 30
            while True:
                handle = wait(node, drive.send_goal_async(goal, feedback_callback=feedback), running, 10)
                if handle.accepted:
                    break
                if time.time() > end:
                    raise TimeoutError('Nav2 keeps rejecting the goal')
                time.sleep(1)
            start, wall = score.t, time.time()
            began = wall
            score.reset()
            result = handle.get_result_async()
            while not result.done() and score.t - start < timeout and time.time() - wall < 3 * timeout \
                    and not stuck(score.trace):
                running.check()
                rclpy.spin_once(node, timeout_sec=0.1)
            row['wall_s'] = round(time.time() - began, 1)
            row.update(reached=int(result.done() and result.result().status == GoalStatus.STATUS_SUCCEEDED),
                       time_s=round(score.t - start, 1), recoveries=recoveries[0], **score.results())
            check_nav2_alive()
            if row['time_s'] < 1.0 and row['path_m'] < 0.05:     # the robot never left: a setup problem, not a result
                raise RuntimeError('the robot did not move')
            trace = os.path.join(out_dir, 'paths', f'{planner}_{controller}_{name}_{trial}.csv')
            os.makedirs(os.path.dirname(trace), exist_ok=True)
            with open(trace, 'w', newline='') as f:
                csv.writer(f).writerows([('t', 'x', 'y', 'yaw', 'v', 'gap'), *score.trace])
    finally:
        node.destroy_node()
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', choices=['python', 'unity'], default='python')
    ap.add_argument('--planner', nargs='+', choices=PLANNERS, default=PLANNERS)
    ap.add_argument('--controller', nargs='+', choices=CONTROLLERS + list(nav_config.TEAM_CONTROLLERS),
                    default=CONTROLLERS)
    ap.add_argument('--scenario', nargs='+', choices=SCENARIOS, default=STUDY_MAPS)
    ap.add_argument('--trials', type=int, default=10)
    ap.add_argument('--first', type=int, default=1, help='first trial number = seed (11 with --trials 4: seeds 11 to 14)')
    ap.add_argument('--timeout', type=float, default=90.0, help='simulated seconds allowed to reach the goal '
                                                                 '(a trip standing still for 20 s ends sooner)')
    ap.add_argument('--editor', action='store_true', help='with --sim unity: press Play in the open editor')
    ap.add_argument('--shard', default='1/1', help="'2/4': do the 2nd of 4 equal parts of the runs. Start the parts as "
                                                    'separate processes, each with its own ROS_DOMAIN_ID and --out runs_2.csv')
    ap.add_argument('--out', default=os.path.join(sims.ROOT, 'results', 'runs.csv'))
    ap.add_argument('--set', default='', help="config/nav.yaml overrides, e.g. 'algorithm.RPP.lookahead_dist=0.4'")
    ap.add_argument('--adaptive', action='store_true', help='run with the adaptive safety distance node')
    ap.add_argument('--no-map', action='store_true', help='the planner starts with an empty map')
    ap.add_argument('--rviz', action='store_true', help='show each run in RViz: for watching, not for measuring')
    a = ap.parse_args()

    extra, variant = {}, []
    if a.set:
        # build the parameters once now, so that a typo stops here and not after a 180 s launch timeout
        share = os.path.join(sims.ROOT, 'ros2_ws/src')
        cfg = nav_config.merged(os.path.join(share, 'terrain_nav_bringup/config/nav.yaml'), a.set)
        os.remove(nav_config.nav2_params(os.path.join(share, 'terrain_navigation/config/nav2_params.yaml'), cfg))
        extra['set'] = a.set
        variant.append(a.set)
    if a.adaptive:
        extra['adaptive'] = 'true'
        variant.insert(0, 'adaptive')
    if a.no_map:
        extra['map'] = 'false'
        variant.append('no map')
    variant = ' '.join(variant)
    if a.rviz:
        extra['rviz'] = 'true'

    # algorithms take turns, so that an interrupted or slowed-down run is unfair to none of them
    runs = [(p, c, s, t) for t, s, p, c in
            itertools.product(range(a.first, a.first + a.trials), a.scenario, a.planner, a.controller)]
    part, parts = map(int, a.shard.split('/'))
    runs = runs[part - 1::parts]     # cut before skipping finished runs, so that a resumed shard keeps its share
    out_dir = os.path.dirname(os.path.abspath(a.out))
    os.makedirs(out_dir, exist_ok=True)
    new = not os.path.exists(a.out)
    if not new:
        with open(a.out, newline='') as f:
            rows = csv.DictReader(f)
            if rows.fieldnames != FIELDS:
                ap.error(f'{a.out} has other columns: choose another --out')
            done = {(r['planner'], r['controller'], r['scenario'], int(r['trial'])) for r in rows
                    if r['sim'] == a.sim and r['variant'] == variant}
        runs = [r for r in runs if r not in done]
    signal.signal(signal.SIGINT, signal.default_int_handler)   # a part started in the background by a script has SIGINT ignored
    rclpy.init()
    with open(a.out, 'a', newline='') as f:   # appends: an interrupted benchmark keeps its rows
        out = csv.DictWriter(f, FIELDS)
        if new:
            out.writeheader()
        for round_ in (1, 2):    # a second pass over the trips that could not be run, so that none is left to a manual rerun
            missing = []
            for i, (planner, controller, name, trial) in enumerate(runs, 1):
                label = f'[{i}/{len(runs)}] {planner}+{controller} {name} #{trial}'
                row = None
                for attempt in (1, 2, 3):    # a Nav2 that starts slowly is not the algorithm's fault: try again
                    if attempt > 1:
                        time.sleep(30)       # let a busy machine settle
                    try:
                        row = one_run(a.sim, planner, controller, name, trial, a.timeout, a.editor, extra, out_dir)
                        break
                    except (TimeoutError, RuntimeError, subprocess.SubprocessError) as e:
                        print(f'{label}: attempt {attempt} NOT RUN, {e}', flush=True)
                        keep_log(out_dir, f'{planner}_{controller}_{name}_{trial}_{round_}{attempt}')
                if row is None:    # a broken setup is not a result of the algorithm: write no row
                    missing.append((planner, controller, name, trial))
                    continue
                out.writerow(dict(row, trial=trial, variant=variant))
                f.flush()
                print(f'{label}: {"reached" if row["reached"] else "failed"} in {row["time_s"]} s, '
                      f'clearance {row["min_clearance_m"]} m, collisions {row["collisions"]}', flush=True)
            runs = missing
            if not runs:
                break
            print(f'{len(runs)} trips could not be run: another pass in 60 s', flush=True)
            time.sleep(60)
    failures = len(runs)
    print(f'results in {a.out}')
    raise SystemExit(1 if failures else 0)


if __name__ == '__main__':
    main()
