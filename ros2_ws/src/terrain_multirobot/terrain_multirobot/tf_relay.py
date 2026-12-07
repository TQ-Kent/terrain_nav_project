"""Copies the global /tf and /tf_static into <namespace>/tf and <namespace>/tf_static.

Unity publishes one global /tf for every robot, but Nav2's navigation_launch.py remaps /tf to the relative
name `tf`, so a Nav2 stack started under a namespace listens on /<namespace>/tf.

It also publishes the other robots' outlines on <namespace>/peers for the costmaps and collision monitor.
"""
import math
import re

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from .peers import peer_points


class TfRelay(Node):
    def __init__(self):
        super().__init__('tf_relay')
        self.declare_parameter('namespace', 'robot0')
        ns = self.get_parameter('namespace').value.strip('/')
        dyn = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        static = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.ns, self.dyn, self.static = ns, dyn, static
        self.dyn_pub = self.create_publisher(TFMessage, f'/{ns}/tf', dyn)
        self.static_pub = self.create_publisher(TFMessage, f'/{ns}/tf_static', static)
        self.peers_pub = self.create_publisher(PointCloud2, f'/{ns}/peers', 10)
        self.peers = {}   # namespace -> (stamp, x, y, yaw)
        self.subs = []
        self.heard = False
        self.subscribe()
        # wall clock: these must run before the simulator publishes /clock
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(2.0, self.resubscribe_if_silent, clock=steady)
        self.create_timer(0.1, self.publish_peers, clock=steady)

    def subscribe(self):
        self.subs = [self.create_subscription(TFMessage, '/tf', self.on_tf, self.dyn),
                     self.create_subscription(TFMessage, '/tf_static', self.static_pub.publish, self.static)]

    def resubscribe_if_silent(self):
        # a subscription made before the endpoint's /tf publisher existed never receives anything
        if not self.heard:
            for sub in self.subs:
                self.destroy_subscription(sub)
            self.subscribe()

    def on_tf(self, msg):
        self.heard = True
        self.dyn_pub.publish(msg)
        for t in msg.transforms:
            match = re.fullmatch(r'(robot\d+)/base_footprint', t.child_frame_id)
            if match and match.group(1) != self.ns:
                q, p = t.transform.rotation, t.transform.translation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                self.peers[match.group(1)] = (t.header.stamp, p.x, p.y, yaw)

    def publish_peers(self):
        if not self.peers:
            return
        header = Header(frame_id='odom', stamp=max((v[0] for v in self.peers.values()),
                                                   key=lambda s: (s.sec, s.nanosec)))
        points = [(x, y, 0.2) for x, y in peer_points([v[1:] for v in self.peers.values()])]
        self.peers_pub.publish(point_cloud2.create_cloud_xyz32(header, points))


def main(args=None):
    rclpy.init(args=args)
    node = TfRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
