#!/usr/bin/env python3
"""Drive one goal per run and score it. One CSV row per run.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/benchmark.py                                     # everything: 16 pairs x 9 scenarios x 10 (~a day)
    python3 tools/benchmark.py --planner Smac2D --controller RPP DWB --scenario gap wall --trials 3
    python3 tools/benchmark.py --adaptive --out results/adaptive.csv ...
    python3 tools/benchmark.py --sim unity ...                     # Unity editor closed (or add --editor)

Scores come from the true robot pose (/odom) and the scenario file, so both simulators are judged by the same code.
Then: python3 tools/report.py
"""
import argparse
import csv
import glob
import itertools
import math
import os
import time

import sims  # sets the ROS environment: import before rclpy

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient

from terrain_nav_bringup import nav_config, scenario

PLANNERS = ['NavFn', 'Smac2D', 'SmacHybrid', 'ThetaStar']
CONTROLLERS = ['DWB', 'RPP', 'MPPI', 'Graceful']
SCENARIO_DIR = os.path.join(sims.ROOT, 'ros2_ws/src/terrain_nav_bringup/scenarios')
SCENARIOS = sorted(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(SCENARIO_DIR, '*.json')))
FIELDS = ['sim', 'planner', 'controller', 'scenario', 'trial', 'reached', 'time_s', 'path_m', 'min_clearance_m',
          'collisions', 'recoveries', 'planning_ms', 'variant']
TOUCH = 0.005    # m: closer than this is a collision


class Score:
    """Follows the true pose and accumulates path length, clearance and collisions."""

    def __init__(self, world):
        self.world = world
        self.last = self.moving_since = self.t = None
        self.path = 0.0
        self.clearance = math.inf
        self.collisions = 0
        self.touching = False

    def add(self, t, x, y, yaw):
        self.t = t
        if self.last:
            self.path += math.hypot(x - self.last[0], y - self.last[1])
        self.last = (x, y)
        if self.moving_since is None and math.hypot(x, y) > scenario.MOVE_THRESHOLD:
            self.moving_since = t
        gap = scenario.clearance(self.world, 0.0 if self.moving_since is None else t - self.moving_since, x, y, yaw)
        self.clearance = min(self.clearance, gap)
        if gap <= TOUCH and not self.touching:
            self.collisions += 1
        self.touching = gap <= TOUCH


def wait(node, future, running, seconds):
    end = time.time() + seconds
    while not future.done():
        if time.time() > end:
            raise TimeoutError('no answer from Nav2')
        running.check()
        rclpy.spin_once(node, timeout_sec=0.1)
    return future.result()


def one_run(sim, planner, controller, name, timeout, editor, extra):
    world = scenario.load(os.path.join(SCENARIO_DIR, name + '.json'))
    score = Score(world)
    node = rclpy.create_node('benchmark')

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        score.add(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw)

    node.create_subscription(Odometry, '/odom', on_odom, 50)
    plan = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    drive = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    row = {'sim': sim, 'planner': planner, 'controller': controller, 'scenario': name, 'reached': 0}
    try:
        with sims.Running(sim, os.path.join(SCENARIO_DIR, name + '.json'), editor=editor,
                          planner=planner, controller=controller, **extra) as running:
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = float(world['goal']['x'])
            goal.pose.pose.position.y = float(world['goal']['y'])
            goal.pose.pose.orientation.w = 1.0

            # ready when the simulator is publishing and Nav2 can plan to the goal
            end = time.time() + 180
            planning_ms = None
            while planning_ms is None:
                if time.time() > end:
                    raise TimeoutError('simulator or Nav2 not ready after 180 s')
                running.check()
                rclpy.spin_once(node, timeout_sec=0.5)
                if score.t is None or not plan.server_is_ready() or not drive.server_is_ready():
                    continue
                request = ComputePathToPose.Goal(goal=goal.pose, planner_id='GridBased', use_start=False)
                asked = time.time()
                handle = wait(node, plan.send_goal_async(request), running, 10)
                if handle.accepted:
                    answer = wait(node, handle.get_result_async(), running, 20)
                    if answer.status == GoalStatus.STATUS_SUCCEEDED:
                        # real-clock round trip: Nav2's own figure is in simulated time, too coarse (reads 0)
                        planning_ms = round((time.time() - asked) * 1000, 1)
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
            score.path, score.clearance, score.collisions = 0.0, math.inf, 0
            result = handle.get_result_async()
            while not result.done() and score.t - start < timeout and time.time() - wall < 3 * timeout:
                running.check()
                rclpy.spin_once(node, timeout_sec=0.1)
            row.update(reached=int(result.done() and result.result().status == GoalStatus.STATUS_SUCCEEDED),
                       time_s=round(score.t - start, 1), path_m=round(score.path, 2),
                       min_clearance_m=round(score.clearance, 3), collisions=score.collisions,
                       recoveries=recoveries[0])
    finally:
        node.destroy_node()
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--sim', choices=['python', 'unity'], default='python')
    ap.add_argument('--planner', nargs='+', choices=PLANNERS, default=PLANNERS)
    ap.add_argument('--controller', nargs='+', choices=CONTROLLERS, default=CONTROLLERS)
    ap.add_argument('--scenario', nargs='+', choices=SCENARIOS, default=[s for s in SCENARIOS if not s.startswith('arena_')])
    ap.add_argument('--trials', type=int, default=10)
    ap.add_argument('--timeout', type=float, default=90.0, help='simulated seconds allowed to reach the goal')
    ap.add_argument('--editor', action='store_true', help='with --sim unity: press Play in the open editor')
    ap.add_argument('--out', default=os.path.join(sims.ROOT, 'results', 'runs.csv'))
    ap.add_argument('--set', default='', help="config/nav.yaml overrides, e.g. 'algorithm.RPP.lookahead_dist=0.4'")
    ap.add_argument('--adaptive', action='store_true', help='run with the adaptive safety distance node')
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
    variant = ' '.join(variant)

    runs = list(itertools.product(a.planner, a.controller, a.scenario, range(1, a.trials + 1)))
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    new = not os.path.exists(a.out)
    if not new:
        with open(a.out, newline='') as f:
            if next(csv.reader(f), None) != FIELDS:
                ap.error(f'{a.out} has other columns: choose another --out')
    rclpy.init()
    failures = 0
    with open(a.out, 'a', newline='') as f:   # appends: an interrupted benchmark keeps its rows
        out = csv.DictWriter(f, FIELDS)
        if new:
            out.writeheader()
        for i, (planner, controller, name, trial) in enumerate(runs, 1):
            label = f'[{i}/{len(runs)}] {planner}+{controller} {name} #{trial}'
            try:
                row = one_run(a.sim, planner, controller, name, a.timeout, a.editor, extra)
            except (TimeoutError, RuntimeError) as e:
                # a broken setup is not a result of the algorithm: report it, write no row
                failures += 1
                print(f'{label}: NOT RUN, {e}', flush=True)
                continue
            out.writerow(dict(row, trial=trial, variant=variant))
            f.flush()
            print(f'{label}: {"reached" if row["reached"] else "failed"} in {row["time_s"]} s, '
                  f'clearance {row["min_clearance_m"]} m, collisions {row["collisions"]}', flush=True)
    print(f'results in {a.out}')
    raise SystemExit(1 if failures else 0)


if __name__ == '__main__':
    main()
