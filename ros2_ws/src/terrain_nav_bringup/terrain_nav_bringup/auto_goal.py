"""Sends the map's own goal to Nav2, once. On with auto_goal:=true; off by default (the benchmark sends its own)."""
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from terrain_nav_bringup import scenario


def goal_for(world):
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = float(world['goal']['x'])
    goal.pose.pose.position.y = float(world['goal']['y'])
    goal.pose.pose.orientation.w = 1.0
    return goal


def main():
    rclpy.init()
    node = rclpy.create_node('auto_goal')
    try:
        node.declare_parameter('scenario', '')
        goal = goal_for(scenario.load(node.get_parameter('scenario').value))
        client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        scans = []
        node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
        # no scan until the simulator runs: with Unity, until you press Play
        while rclpy.ok() and not (scans and client.server_is_ready()):
            rclpy.spin_once(node, timeout_sec=0.5)
        while rclpy.ok():
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, sent, timeout_sec=5.0)
            if sent.done() and sent.result().accepted:
                p = goal.pose.pose.position
                node.get_logger().info(f'goal sent: x {p.x}, y {p.y}')
                break
            time.sleep(1)   # Nav2 rejects goals until it has finished starting
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
