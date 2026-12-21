"""Python stand-in for the Unity scene: same topics, frames, rates and robot on the same scenario file.

Publishes /clock (50 Hz), TF odom->base_footprint->base_link->base_scan and /odom (20 Hz), /scan (10 Hz);
drives from /cmd_vel with Unity's speed caps and 0.5 s command timeout.
Not modelled: wheel slip, contact physics, frame-time jitter.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Point, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from terrain_nav_bringup import scenario

STEP = 0.02
MAX_LINEAR, MAX_ANGULAR, CMD_TIMEOUT = 1.0, 2.0, 0.5    # AGVController on the Unity robot


def world_markers(world, t):
    """The true obstacles and the goal, for RViz. Red = not in the planner's map, orange = moving. Blue ring = lidar range."""
    shapes = [(Marker.CUBE, b['x'], b['y'], b['w'], b['h'], 0.5, (0.6, 0.6, 0.6)) for b in world['boxes']]
    for circles, color in ((world['circles'], (0.6, 0.6, 0.6)), (world['unmapped'], (0.9, 0.1, 0.1)),
                           ([dict(m, x=xy[0], y=xy[1]) for m in world['movers']
                             for xy in [scenario.mover_position(m, t)]], (1.0, 0.5, 0.0))):
        shapes += [(Marker.CYLINDER, c['x'], c['y'], 2 * c['r'], 2 * c['r'], 0.5, color) for c in circles]
    shapes.append((Marker.CYLINDER, world['goal']['x'], world['goal']['y'], 0.5, 0.5, 0.01, (0.1, 0.8, 0.2)))
    out = MarkerArray()
    for i, (kind, x, y, sx, sy, sz, color) in enumerate(shapes):
        m = Marker(id=i, type=kind)
        m.header.frame_id = 'map'
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), sz / 2
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), sz
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        out.markers.append(m)
    ring = Marker(id=len(shapes), type=Marker.LINE_STRIP, frame_locked=True)    # the lidar's reach, moves with the robot
    ring.header.frame_id = 'base_scan'
    ring.scale.x = 0.03
    ring.color.r, ring.color.g, ring.color.b, ring.color.a = 0.15, 0.5, 0.9, 0.9
    ring.points = [Point(x=scenario.RANGE_MAX * math.cos(a * math.pi / 48), y=scenario.RANGE_MAX * math.sin(a * math.pi / 48)) for a in range(97)]
    out.markers.append(ring)
    return out


class Sim(Node):

    def __init__(self):
        super().__init__('python_sim', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=False)])
        self.declare_parameter('scenario', '')
        # matched to the Unity wheel drive with tools/check_parity.py
        self.declare_parameter('linear_accel', 4.0)
        self.declare_parameter('angular_accel', 12.0)
        self.declare_parameter('turn_efficiency', 0.93)      # wheel slip: Unity turns slower than commanded
        self.world = scenario.load(self.get_parameter('scenario').value)
        self.accel = self.get_parameter('linear_accel').value
        self.angular_accel = self.get_parameter('angular_accel').value
        self.turn_efficiency = self.get_parameter('turn_efficiency').value

        self.x = self.y = self.yaw = self.v = self.w = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_time = -1e9
        self.t = 0.0
        self.steps = 0
        self.moving_since = None

        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.world_pub = self.create_publisher(MarkerArray, '/world', 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_static()
        self.start = time.monotonic()
        self.create_timer(STEP, self.tick)
        self.get_logger().info(f'python simulator: {self.world.get("about", "")}')

    def publish_static(self):
        out = []
        for parent, child, x, z in (('base_footprint', 'base_link', 0.0, 0.01),
                                    ('base_link', 'base_scan', scenario.LIDAR_X, 0.122)):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.z = x, z
            t.transform.rotation.w = 1.0
            out.append(t)
        self.static_tf.sendTransform(out)

    def on_cmd(self, msg):
        self.cmd = (msg.linear.x, msg.angular.z)
        self.cmd_time = self.t

    def mover_time(self):
        return 0.0 if self.moving_since is None else self.t - self.moving_since

    def tick(self):
        # fixed steps, as many as wall time calls for (a busy machine delays timers); never more than 5 at once
        for _ in range(min(int((time.monotonic() - self.start - self.t) / STEP), 5)):
            self.step()
        self.start = max(self.start, time.monotonic() - self.t - 5 * STEP)

    def step(self):
        self.t += STEP
        self.steps += 1
        cv, cw = self.cmd if self.t - self.cmd_time < CMD_TIMEOUT else (0.0, 0.0)
        cv = max(-MAX_LINEAR, min(MAX_LINEAR, cv))
        cw = max(-MAX_ANGULAR, min(MAX_ANGULAR, cw))
        self.v += max(-self.accel * STEP, min(self.accel * STEP, cv - self.v))
        self.w += max(-self.angular_accel * STEP, min(self.angular_accel * STEP, cw - self.w))
        yaw = (self.yaw + self.w * self.turn_efficiency * STEP + math.pi) % (2 * math.pi) - math.pi
        x = self.x + self.v * math.cos(yaw) * STEP
        y = self.y + self.v * math.sin(yaw) * STEP
        mt = self.mover_time()
        new = scenario.clearance(self.world, mt, x, y, yaw)
        # blocked by an obstacle, unless the move gets the robot further out of it
        if new > 0 or new >= scenario.clearance(self.world, mt, self.x, self.y, self.yaw):
            self.x, self.y, self.yaw = x, y, yaw
        else:
            self.v = self.w = 0.0
        if self.moving_since is None and math.hypot(self.x, self.y) > scenario.MOVE_THRESHOLD:
            self.moving_since = self.t
        self.publish()

    def publish(self):
        stamp = rclpy.time.Time(nanoseconds=int(round(self.t * 1e9))).to_msg()
        self.clock_pub.publish(Clock(clock=stamp))
        # 20 Hz out of 50 Hz steps: every 2nd and 3rd step alternately
        if (self.steps * 2) % 5 < 2:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id, t.child_frame_id = 'odom', 'base_footprint'
            t.transform.translation.x, t.transform.translation.y = self.x, self.y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
            self.tf.sendTransform(t)
            odom = Odometry()
            odom.header, odom.child_frame_id = t.header, t.child_frame_id
            odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
            odom.pose.pose.orientation = t.transform.rotation
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.v, self.w * self.turn_efficiency
            self.odom_pub.publish(odom)
        if self.steps % 5 == 0:
            msg = LaserScan()
            msg.header.stamp, msg.header.frame_id = stamp, 'base_scan'
            msg.angle_min, msg.angle_max = float(scenario.BEAMS[0]), float(scenario.BEAMS[-1])
            msg.angle_increment = float(scenario.BEAMS[1] - scenario.BEAMS[0])
            msg.scan_time, msg.range_min, msg.range_max = 0.1, scenario.RANGE_MIN, scenario.RANGE_MAX
            msg.ranges = scenario.raycast(self.world, self.mover_time(), self.x, self.y, self.yaw).tolist()
            self.scan_pub.publish(msg)
            self.world_pub.publish(world_markers(self.world, self.mover_time()))


def main(args=None):
    rclpy.init(args=args)
    node = Sim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
