"""The ROS node that runs one of the controllers in this package, chosen with controller:=NAME.

Nav2 still plans the route (/plan) and decides when the goal is reached; this node drives instead of Nav2's controller.
Its commands go through the same velocity smoother and collision monitor as Nav2's controllers.
"""
import json
import math
from collections import Counter, deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from team_controllers.adaptive_hybrid import AdaptiveHybrid
from team_controllers.adaptive_swerve import AdaptiveSwerve
from team_controllers.apf import Apf
from team_controllers.common import DT
from team_controllers.pure_pursuit import PurePursuit
from team_controllers.scan_walls import ScanWalls
from team_controllers.stop_wait import StopWait
from team_controllers.swerve import Swerve
from team_controllers.tracker import Tracker
from team_controllers.vfh import Vfh
from team_controllers.vo_ttc import VoTtc
from terrain_nav_bringup import scenario   # only for the lidar's position on the robot

CONTROLLERS = {'AdaptiveHybrid': AdaptiveHybrid, 'VO_TTC': VoTtc, 'StopWait': StopWait, 'VFH': Vfh, 'APF': Apf,
               'PurePursuit': PurePursuit, 'Swerve': Swerve,
               'AdaptiveSwerve': AdaptiveSwerve}
STOP_AT = 0.20        # m: stop driving here (Nav2 reports success within 0.25 m)


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def pose_at(odom, t):
    """Where the robot was at time t: the nearest /odom pose, moved on with its speed and turn rate.

    Unity's /odom is up to 0.07 s away from a scan. Without this, walls seem to move while the robot turns."""
    t0, x, y, yaw, v, w = min(odom, key=lambda o: abs(o[0] - t))
    dt = t - t0
    return x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt


class ControllerNode(Node):
    def __init__(self):
        super().__init__('team_controller')
        name = self.declare_parameter('controller', 'AdaptiveHybrid').value
        v_max = self.declare_parameter('max_speed', 0.5).value
        w_max = self.declare_parameter('max_turn', 1.5).value
        self.walls = ScanWalls()   # no map: fixed obstacles are what the lidar sees staying in place
        self.controller = CONTROLLERS[name](self.walls, v_max, w_max)
        self.tracker = Tracker(split=self.controller.split_movers)
        self.odom = deque(maxlen=100)   # (time, x, y, yaw, v, w)
        self.tracks, self.wps, self.scan_time = [], [], None
        self.ticks = Counter()
        self.out = self.create_publisher(Twist, 'cmd_vel_nav', 10)
        self.decision = self.create_publisher(String, '/team_controller/decision', 10)   # for the demo view
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        self.create_timer(DT, self.drive)

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom.append((seconds(m.header.stamp), p.x, p.y, yaw, m.twist.twist.linear.x, m.twist.twist.angular.z))

    def on_plan(self, m):
        self.wps = [(p.pose.position.x, p.pose.position.y) for p in m.poses]

    def on_scan(self, scan):
        if not self.odom:
            return
        t = seconds(scan.header.stamp)
        x, y, yaw = pose_at(self.odom, t)
        lx, ly = x + scenario.LIDAR_X * math.cos(yaw), y + scenario.LIDAR_X * math.sin(yaw)
        ranges = np.asarray(scan.ranges, dtype=float)
        angles = yaw + scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        ok = np.isfinite(ranges) & (ranges > scan.range_min) & (ranges < scan.range_max)
        px, py = lx + ranges[ok] * np.cos(angles[ok]), ly + ranges[ok] * np.sin(angles[ok])
        # shortcut: /odom is exact in both simulators; a real robot's would drift
        reach = np.where(ranges < scan.range_max, ranges, scan.range_max)   # nothing hit (inf): empty up to the maximum
        moving = self.walls.update(t, px, py, (lx, ly, yaw + scan.angle_min), reach, self.tracks)
        dt = DT if self.scan_time is None else max(0.01, t - self.scan_time)
        self.scan_time = t
        self.tracks = self.tracker.step(lx, ly, px[moving], py[moving], dt)

    def drive(self):
        if not self.odom or len(self.wps) < 2:
            return
        t, x, y, yaw, v, w = self.odom[-1]
        command = Twist()
        if math.hypot(self.wps[-1][0] - x, self.wps[-1][1] - y) > STOP_AT:
            command.linear.x, command.angular.z = self.controller.step(t, (x, y, yaw), (v, w), self.tracks, self.wps)
            if hasattr(self.controller, 'mode'):
                self.ticks[self.controller.mode] += 1
                if sum(self.ticks.values()) % 50 == 0:
                    self.get_logger().info(f'ticks per mode {dict(self.ticks)}, tracks {len(self.tracks)}')
        self.out.publish(command)
        self.publish_decision(x, y, yaw, command)

    def publish_decision(self, x, y, yaw, command):
        """What the robot is doing and why, as JSON (Unity's JsonUtility cannot read nested lists, so points are flat)."""
        v, w = command.linear.x, command.angular.z
        cause = getattr(self.controller, 'cause', None)
        local = []
        for x, y in getattr(self.controller, 'path', []):   # Swerve: the path it chose
            local += [round(x, 3), round(y, 3)]
        for _ in range(0 if local else 10):   # shortcut: the command held for 2 s, not the controller's own plan
            yaw += w * 0.2
            x, y = x + v * math.cos(yaw) * 0.2, y + v * math.sin(yaw) * 0.2
            local += [round(x, 3), round(y, 3)]
        self.decision.publish(String(data=json.dumps({
            'mode': getattr(self.controller, 'mode', 'DRIVE'), 'trigger': getattr(self.controller, 'trigger', ''),
            'v': round(v, 3), 'w': round(w, 3), 'local': local, 'mover_radius': self.controller.mover_radius,
            'cause': next((i for i, t in enumerate(self.tracks) if t is cause), -1),   # which track, -1 = none
            'tracks': [{'x': round(t.x, 3), 'y': round(t.y, 3), 'vx': round(t.vx, 3), 'vy': round(t.vy, 3), 'r': round(t.r, 3)}
                       for t in self.tracks]})))


def main():
    rclpy.init()
    try:
        rclpy.spin(ControllerNode())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
