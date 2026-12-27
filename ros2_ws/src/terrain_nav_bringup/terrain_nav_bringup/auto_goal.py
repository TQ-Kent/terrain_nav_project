"""Sends the map's own goal to Nav2, once. On with auto_goal:=true; off by default (the benchmark sends its own).

auto_goal:=repeat is the demo: after every trip it picks a new random goal, publishes it on /demo/goal (for Unity to
draw) and sends it. A message on /demo/restart (the Unity Restart button) starts a new trip at once.
"""
import time

import numpy as np
import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from terrain_nav_bringup import scenario


def goal_for(world):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = float(world['goal']['x'])
    goal.pose.pose.position.y = float(world['goal']['y'])
    goal.pose.pose.orientation.w = 1.0
    return goal


def random_goal(world, last, rng, clearance=0.5, far=1.5):
    """A point at least `clearance` from every wall and `far` from `last`, as the dict a map file uses."""
    dist, ox, oy = scenario.grid(world)
    rows, cols = np.nonzero(dist > clearance)
    x, y = ox + (cols + 0.5) * 0.05, oy + (rows + 0.5) * 0.05
    ok = np.hypot(x - last['x'], y - last['y']) >= far
    i = rng.choice(np.nonzero(ok)[0])
    return {'x': float(x[i]), 'y': float(y[i])}


def main():
    rclpy.init()
    node = rclpy.create_node('auto_goal')
    try:
        node.declare_parameter('scenario', '')
        node.declare_parameter('repeat', False)
        world = scenario.load(node.get_parameter('scenario').value)
        repeat = node.get_parameter('repeat').value
        goal = goal_for(world)
        client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        scans, restart = [], []
        node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
        node.create_subscription(String, '/demo/restart', restart.append, 10)
        shown = node.create_publisher(PoseStamped, '/demo/goal', 10)
        node.create_timer(1.0, lambda: shown.publish(PoseStamped(header=goal.pose.header, pose=goal.pose.pose)))
        # no scan until the simulator runs: with Unity, until you press Play
        while rclpy.ok() and not (scans and client.server_is_ready()):
            rclpy.spin_once(node, timeout_sec=0.5)
        rng = np.random.default_rng()
        while rclpy.ok():
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=5.0)
            if not (sent.done() and sent.result().accepted):
                time.sleep(1)   # Nav2 rejects goals until it has finished starting
                continue
            p = goal.pose.pose.position
            node.get_logger().info(f'goal sent: x {p.x:.2f}, y {p.y:.2f}')
            if not repeat:
                break
            result = sent.result().get_result_async()
            while rclpy.ok() and not result.done() and not restart:
                rclpy.spin_once(node, timeout_sec=0.2)
            if not restart:
                time.sleep(2)   # let the robot be seen at the goal
            restart.clear()
            goal = goal_for(dict(world, goal=random_goal(world, {'x': p.x, 'y': p.y}, rng)))
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
