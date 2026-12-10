#!/usr/bin/env python3
"""How alike are the Python simulator and Unity? Same scenario, same velocity commands, no Nav2.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/check_parity.py              # Unity editor closed (or add --editor)

Compares the first lidar scan, the driven path and how fast the robot speeds up.
Targets: median range difference under 0.05 m, end position within 0.10 m after the 10 s drive.
"""
import argparse
import math
import os
import time

import sims  # sets the ROS environment: import before rclpy

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

# (until this many seconds, linear m/s, angular rad/s): straight, turn on the spot, arc
DRIVE = [(3.0, 0.4, 0.0), (5.0, 0.0, 0.8), (10.0, 0.3, -0.3)]


def record(sim, scenario_file, editor):
    node = rclpy.create_node('parity')
    odom, scans = [], []

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        odom.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw,
                     m.twist.twist.linear.x, m.twist.twist.angular.z))

    node.create_subscription(Odometry, '/odom', on_odom, 100)
    node.create_subscription(LaserScan, '/scan', lambda m: scans.append(np.array(m.ranges)), 10)
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    try:
        with sims.Running(sim, scenario_file, editor=editor, nav='false') as running:
            end = time.time() + 180
            while len(odom) < 40 or len(scans) < 20:     # 2 s of data: the Unity robot has settled
                running.check()
                if time.time() > end:
                    raise TimeoutError(f'{sim}: no odometry or scan')
                rclpy.spin_once(node, timeout_sec=0.1)
            scan = scans[-1]
            start = odom[-1][0]
            track = []
            while odom[-1][0] - start < DRIVE[-1][0] + 1.0:
                running.check()
                t = odom[-1][0] - start
                twist = Twist()
                for until, v, w in DRIVE:
                    if t < until:
                        twist.linear.x, twist.angular.z = v, w
                        break
                cmd.publish(twist)
                n = len(odom)
                while len(odom) == n:
                    running.check()
                    rclpy.spin_once(node, timeout_sec=0.1)
                track.append((odom[-1][0] - start,) + odom[-1][1:])
    finally:
        node.destroy_node()
    return scan, np.array(track)


def rise_time(track, column, target):
    """Seconds until the speed first reaches 90 % of the command."""
    reached = np.nonzero(np.abs(track[:, column]) >= 0.9 * target)[0]
    return float(track[reached[0], 0]) if len(reached) else float('nan')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenario', default='wall', help='the drive needs about 2 m of free space')
    ap.add_argument('--editor', action='store_true', help='press Play in the open Unity editor')
    a = ap.parse_args()
    path = os.path.join(sims.ROOT, 'ros2_ws/src/terrain_nav_bringup/scenarios', a.scenario + '.json')
    rclpy.init()
    results = {sim: record(sim, path, a.editor) for sim in ('python', 'unity')}
    (py_scan, py), (un_scan, un) = results['python'], results['unity']

    both = np.isfinite(py_scan) & np.isfinite(un_scan)
    diff = np.abs(py_scan[both] - un_scan[both])
    print(f'lidar: {both.sum()} beams hit in both, median difference {np.median(diff):.3f} m, '
          f'95 % under {np.percentile(diff, 95):.3f} m, '
          f'{(np.isfinite(py_scan) != np.isfinite(un_scan)).sum()} beams hit in only one')
    for t in (3.0, 5.0, 10.0):
        p, u = (tr[min(np.searchsorted(tr[:, 0], t), len(tr) - 1)] for tr in (py, un))
        print(f'after {t:4.1f} s: python ({p[1]:5.2f}, {p[2]:5.2f}, {math.degrees(p[3]):4.0f} deg)  '
              f'unity ({u[1]:5.2f}, {u[2]:5.2f}, {math.degrees(u[3]):4.0f} deg)  '
              f'apart {math.hypot(p[1] - u[1], p[2] - u[2]):.3f} m')
    print(f'time to reach 0.36 m/s: python {rise_time(py, 4, 0.4):.2f} s, unity {rise_time(un, 4, 0.4):.2f} s')
    print('speed every 0.05 s in unity:', [round(float(v), 2) for v in un[:16, 4]])


if __name__ == '__main__':
    main()
