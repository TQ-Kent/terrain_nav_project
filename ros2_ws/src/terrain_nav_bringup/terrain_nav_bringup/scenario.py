"""Scenario files (scenarios/*.json) and the geometry on them: lidar, clearance, Nav2 map.

One file drives the Python simulator, Unity (ScenarioLoader.cs) and the benchmark scoring.
Coordinates are the ROS map frame in metres; the robot always starts at (0, 0) facing +x.
  boxes:   axis-aligned, centre (x, y), size w along x and h along y
  circles: centre (x, y), radius r
  unmapped: circles the lidar sees but Nav2's map does not contain
  movers:  circles of radius r going back and forth between (x0, y0) and (x1, y1) at `speed`;
           they start moving when the robot does, so every run sees the same motion
"""
import json
import math
import os

import numpy as np

LIDAR_X = -0.064                      # lidar behind the wheel axle, as on the Unity robot
RANGE_MIN, RANGE_MAX = 0.12, 10.0
BEAMS = np.linspace(0.0, math.radians(359.0), 360)   # as set on the Unity robot prefab
MOVE_THRESHOLD = 0.05                 # m the robot travels before movers start
FRONT, REAR, HALF_WIDTH = 0.069, 0.197, 0.153   # robot body around the axle


def _outline(step=0.02):
    """Points along the edge of the robot's rectangle, robot frame."""
    xs = np.linspace(-REAR, FRONT, int((FRONT + REAR) / step) + 2)
    ys = np.linspace(-HALF_WIDTH, HALF_WIDTH, int(2 * HALF_WIDTH / step) + 2)
    return np.concatenate([np.c_[xs, np.full_like(xs, HALF_WIDTH)], np.c_[xs, np.full_like(xs, -HALF_WIDTH)],
                           np.c_[np.full_like(ys, FRONT), ys], np.c_[np.full_like(ys, -REAR), ys]])


OUTLINE = _outline()


def path_of(name, directory=None):
    """'normal' or a path to a .json file -> path."""
    if name.endswith('.json'):
        return os.path.abspath(name)
    if directory is None:
        from ament_index_python.packages import get_package_share_directory
        directory = os.path.join(get_package_share_directory('terrain_nav_bringup'), 'scenarios')
    return os.path.join(directory, name + '.json')


def load(path):
    with open(path) as f:
        s = json.load(f)
    for key in ('boxes', 'circles', 'unmapped', 'movers'):
        s.setdefault(key, [])
    return s


def mover_position(m, t):
    dx, dy = m['x1'] - m['x0'], m['y1'] - m['y0']
    length = math.hypot(dx, dy)
    if length == 0:
        return m['x0'], m['y0']
    d = (max(t, 0.0) * m['speed']) % (2 * length)
    f = (d if d <= length else 2 * length - d) / length
    return m['x0'] + f * dx, m['y0'] + f * dy


def circles_at(s, t):
    """Static circles (mapped and unmapped) plus the movers where they are t seconds after they started."""
    out = [(c['x'], c['y'], c['r']) for c in s['circles'] + s.get('unmapped', [])]
    return out + [(*mover_position(m, t), m['r']) for m in s['movers']]


def raycast(s, t, x, y, yaw):
    """Lidar ranges for a robot at (x, y, yaw), +inf where nothing is hit.

    Like Unity's raycast, a surface closer than RANGE_MIN is not seen."""
    ox, oy = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    dx, dy = np.cos(yaw + BEAMS), np.sin(yaw + BEAMS)
    best = np.full(len(BEAMS), np.inf)

    def keep(distance, valid):
        valid &= (distance >= RANGE_MIN) & (distance <= RANGE_MAX)
        best[valid] = np.minimum(best[valid], distance[valid])

    with np.errstate(divide='ignore', invalid='ignore'):
        for b in s['boxes']:
            tx = (np.array([[b['x'] - b['w'] / 2], [b['x'] + b['w'] / 2]]) - ox) / dx
            ty = (np.array([[b['y'] - b['h'] / 2], [b['y'] + b['h'] / 2]]) - oy) / dy
            near = np.maximum(tx.min(axis=0), ty.min(axis=0))
            far = np.minimum(tx.max(axis=0), ty.max(axis=0))
            keep(near, near <= far)
    for cx, cy, r in circles_at(s, t):
        along = (cx - ox) * dx + (cy - oy) * dy
        disc = r * r - ((cx - ox) ** 2 + (cy - oy) ** 2 - along ** 2)
        keep(along - np.sqrt(np.maximum(disc, 0.0)), disc >= 0)
    return best


def distance_to_obstacles(s, t, px, py):
    """Signed distance from each point to the nearest obstacle (negative inside one)."""
    best = np.full(np.shape(px), np.inf)
    for b in s['boxes']:
        qx = np.abs(px - b['x']) - b['w'] / 2
        qy = np.abs(py - b['y']) - b['h'] / 2
        d = np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0)
        best = np.minimum(best, d)
    for cx, cy, r in circles_at(s, t):
        best = np.minimum(best, np.hypot(px - cx, py - cy) - r)
    return best


def clearance(s, t, x, y, yaw):
    """Gap between the robot's body and the nearest obstacle; <= 0 means touching."""
    c, n = math.cos(yaw), math.sin(yaw)
    px = x + OUTLINE[:, 0] * c - OUTLINE[:, 1] * n
    py = y + OUTLINE[:, 0] * n + OUTLINE[:, 1] * c
    return float(distance_to_obstacles(s, t, px, py).min())


def grid(s, resolution=0.05):
    """(distance to the nearest static obstacle per cell [row = y, col = x], origin x, origin y)."""
    b = s['bounds']
    xs = np.arange(b['x_min'] + resolution / 2, b['x_max'], resolution)
    ys = np.arange(b['y_min'] + resolution / 2, b['y_max'], resolution)
    px, py = np.meshgrid(xs, ys)
    return distance_to_obstacles(dict(s, movers=[], unmapped=[]), 0.0, px, py), b['x_min'], b['y_min']


def write_map(s, directory, resolution=0.05):
    """Nav2 map of the static obstacles; returns the .yaml path."""
    dist, ox, oy = grid(s, resolution)
    image = np.where(dist <= resolution / 2, 0, 254).astype(np.uint8)[::-1]   # top row = largest y
    with open(os.path.join(directory, 'map.pgm'), 'wb') as f:
        f.write(f'P5\n{image.shape[1]} {image.shape[0]}\n255\n'.encode())
        f.write(image.tobytes())
    out = os.path.join(directory, 'map.yaml')
    with open(out, 'w') as f:
        f.write(f'image: map.pgm\nmode: trinary\nresolution: {resolution}\norigin: [{ox}, {oy}, 0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return out
