"""Adaptive safety distance: a wide margin in open space, a narrow one in tight spots.

Sets the local costmap's inflation_radius from each lidar scan. On with adaptive:=true; off by default.
Change radius_for() to try another rule.
"""
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

LOW, HIGH = 0.3, 0.7   # m: limits of the margin (LOW must stay above robot_radius, 0.22)
FACTOR = 0.6           # margin per metre of free space


def radius_for(ranges, range_min, range_max):
    """Margin in m, in 0.1 m steps; None if the scan sees nothing."""
    near = sorted(r for r in ranges if range_min < r < range_max)
    if not near:
        return None
    # the 10th closest reading, so that one stray ray does not decide
    return round(min(HIGH, max(LOW, near[min(9, len(near) - 1)] * FACTOR)), 1)


class Adaptive(Node):
    def __init__(self):
        super().__init__('adaptive')
        self.radius = None
        self.client = self.create_client(SetParameters, '/local_costmap/local_costmap/set_parameters')
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan):
        radius = radius_for(scan.ranges, scan.range_min, scan.range_max)
        if radius in (None, self.radius) or not self.client.service_is_ready():
            return
        self.radius = radius
        p = Parameter('inflation_layer.inflation_radius', value=radius)
        self.client.call_async(SetParameters.Request(parameters=[p.to_parameter_msg()])) \
            .add_done_callback(self.on_answer)
        self.get_logger().info(f'inflation_radius {radius}')

    def on_answer(self, future):
        for result in future.result().results:
            if not result.successful:
                self.get_logger().error(f'costmap refused the radius: {result.reason}')


def main():
    rclpy.init()
    try:
        rclpy.spin(Adaptive())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
