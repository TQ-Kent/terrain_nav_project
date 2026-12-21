#!/usr/bin/env python3
"""Ask each planner for a route on each map, without driving, and take a picture of each map in Unity.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/plan_routes.py --scenario gap dense --out results/unity_study    # Unity editor open

Writes routes.json and maps_img/<map>.png.
"""
import argparse
import json
import os
import subprocess
import time

import sims  # sets the ROS environment: import before rclpy

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient

from benchmark import SCENARIO_DIR, wait
from terrain_nav_bringup import scenario

# NavFn is launched as the default, so it sits in the 'GridBased' slot; the others keep their names
PLANNER_IDS = {'NavFn': 'GridBased', 'Smac2D': 'Smac2D', 'SmacHybrid': 'SmacHybrid', 'ThetaStar': 'ThetaStar'}


def routes_on(name, picture):
    path = os.path.join(SCENARIO_DIR, name + '.json')
    goal = scenario.load(path)['goal']
    node = rclpy.create_node('plan_routes')
    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    out = {}
    with sims.Running('unity', path, editor=True, planner='NavFn', controller='RPP') as running:
        request = ComputePathToPose.Goal(planner_id='GridBased', use_start=False)
        request.goal.header.frame_id = 'map'
        request.goal.pose.position.x, request.goal.pose.position.y = float(goal['x']), float(goal['y'])
        request.goal.pose.orientation.w = 1.0

        def ask(planner_id):
            request.planner_id = planner_id
            asked = time.time()
            handle = wait(node, client.send_goal_async(request), running, 10)
            if not handle.accepted:
                return None
            answer = wait(node, handle.get_result_async(), running, 30)
            if answer.status != GoalStatus.STATUS_SUCCEEDED:
                return None
            return {'ms': round((time.time() - asked) * 1000, 1),
                    'points': [(round(p.pose.position.x, 3), round(p.pose.position.y, 3))
                               for p in answer.result.path.poses]}

        end = time.time() + 180
        while not (client.wait_for_server(1.0) and ask('GridBased')):   # until Nav2 and Unity are ready
            running.check()
            if time.time() > end:
                raise TimeoutError('not ready after 180 s')
            time.sleep(1)
        for planner, planner_id in PLANNER_IDS.items():
            out[planner] = ask(planner_id)
        os.makedirs(os.path.dirname(picture), exist_ok=True)
        subprocess.run(['unity', 'command', '--project-path', sims.PROJECT, 'capture', 'game_view',
                        '--output-path', picture], check=True, capture_output=True, timeout=60)
    node.destroy_node()
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenario', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    out = os.path.abspath(a.out)
    target = os.path.join(out, 'routes.json')
    routes = {}
    if os.path.exists(target):
        with open(target) as f:
            routes = json.load(f)
    rclpy.init()
    for name in a.scenario:
        if name in routes:
            continue
        try:
            routes[name] = routes_on(name, os.path.join(out, 'maps_img', name + '.png'))
        except (TimeoutError, RuntimeError, subprocess.SubprocessError) as e:
            print(f'{name}: NOT RUN, {e}', flush=True)
            continue
        print(name, {p: (r and r['ms']) for p, r in routes[name].items()}, flush=True)
        with open(target, 'w') as f:
            json.dump(routes, f)


if __name__ == '__main__':
    main()
