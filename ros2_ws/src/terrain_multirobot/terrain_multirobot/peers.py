"""Where the other robots are, as obstacle points. The lidar plane passes over a robot body, so
Nav2 cannot see peers in the scan."""
import math

# TurtleBot3 waffle outline as a circle in base_footprint: its centre is behind the axle
CENTRE_X = -0.064
RADIUS = 0.18


def peer_points(poses):
    """poses: [(x, y, yaw)] -> [(x, y)] on each robot's outline, under 5 cm apart (one costmap cell)."""
    count = math.ceil(2 * math.pi * RADIUS / 0.05)
    points = []
    for x, y, yaw in poses:
        cx, cy = x + CENTRE_X * math.cos(yaw), y + CENTRE_X * math.sin(yaw)
        points += [(cx + RADIUS * math.cos(2 * math.pi * i / count), cy + RADIUS * math.sin(2 * math.pi * i / count))
                   for i in range(count)]
    return points
