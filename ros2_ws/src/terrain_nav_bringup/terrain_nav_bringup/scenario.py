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
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

LIDAR_X = -0.064                      # lidar behind the wheel axle, as on the Unity robot
RANGE_MIN, RANGE_MAX = 0.12, 3.5      # TurtleBot3 LDS-01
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


def looped(points, travel=2.0, near=0.3):
    """True when the path comes back within `near` m of a place it left at least `travel` m of driving earlier."""
    p = np.asarray(points, float)
    keep = [0]
    for i in range(1, len(p)):       # drop standing-still samples, so that waiting does not count as driving
        if np.hypot(*(p[i] - p[keep[-1]])) >= 0.05:
            keep.append(i)
    p = p[keep]
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    for i in range(len(p)):
        later = np.where(along - along[i] >= travel)[0]
        if len(later) and (np.hypot(*(p[later] - p[i]).T) < near).any():
            return True
    return False


def mover_position(m, t):
    """Where a mover is t seconds after it starts; "t0" (s) makes it start further along its track."""
    dx, dy = m['x1'] - m['x0'], m['y1'] - m['y0']
    length = math.hypot(dx, dy)
    if length == 0:
        return m['x0'], m['y0']
    d = ((max(t, 0.0) + m.get('t0', 0.0)) * m['speed']) % (2 * length)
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


HALF_WIDTH = 0.135       # m, the robot is 0.27 m wide
ROBOT_R = 0.17           # m, radius used when judging whether a mover can be passed


def shortest_route(world, cell=0.05):
    """(length, points) of the shortest route from the start (0, 0) to the goal for the robot's width,
    ignoring moving obstacles (8-connected grid)."""
    b, goal = world['bounds'], world['goal']
    xs = np.arange(b['x_min'] + cell / 2, b['x_max'], cell)
    ys = np.arange(b['y_min'] + cell / 2, b['y_max'], cell)
    px, py = np.meshgrid(xs, ys)
    free = distance_to_obstacles(dict(world, movers=[]), 0.0, px, py) > HALF_WIDTH
    index = np.arange(free.size).reshape(free.shape)
    rows, cols, costs = [], [], []
    for dy, dx in ((0, 1), (1, 0), (1, 1), (1, -1)):
        h, w = free.shape
        a = (slice(0, h - dy), slice(max(0, -dx), w - max(0, dx)))
        c = (slice(dy, h), slice(max(0, dx), w - max(0, -dx)))
        ok = free[a] & free[c]
        rows.append(index[a][ok]), cols.append(index[c][ok])
        costs.append(np.full(ok.sum(), cell * math.hypot(dx, dy)))
    graph = coo_matrix((np.concatenate(costs), (np.concatenate(rows), np.concatenate(cols))), (free.size, free.size))

    def node(x, y):
        return index[np.abs(ys - y).argmin(), np.abs(xs - x).argmin()]

    dist, before = dijkstra(graph.tocsr(), directed=False, indices=node(0.0, 0.0), return_predecessors=True)
    end = node(goal['x'], goal['y'])
    if not np.isfinite(dist[end]):
        return math.inf, []
    cells = [end]
    while cells[-1] != node(0.0, 0.0):
        cells.append(before[cells[-1]])
    return float(dist[end]), [(float(xs[c % free.shape[1]]), float(ys[c // free.shape[1]])) for c in cells[::-1]]


def solvable(world, speed=0.5, margin=0.10, seconds=80.0, cell=0.1):
    """Can a robot get from the start to the goal without touching a mover, if it may wait anywhere?

    Steps through time on a grid: each step the robot stays or moves one cell (up, down, left, right: `cell / speed`
    seconds), and may only stand where no wall is closer than its half width and no mover closer than its radius +
    margin. shortcut: no diagonal moves and no turning, so it is a little slower than the robot; a trip it calls
    solvable certainly has a way through, one it calls unsolvable may have a tight one."""
    b, goal = world['bounds'], world['goal']
    xs = np.arange(b['x_min'] + cell / 2, b['x_max'], cell)
    ys = np.arange(b['y_min'] + cell / 2, b['y_max'], cell)
    px, py = np.meshgrid(xs, ys)
    free_static = distance_to_obstacles(dict(world, movers=[]), 0.0, px, py) > HALF_WIDTH
    at = lambda x, y: (int(np.abs(ys - y).argmin()), int(np.abs(xs - x).argmin()))
    here = np.zeros_like(free_static)
    here[at(0.05, 0.0)] = True                               # the movers start once the robot has moved 0.05 m
    end = at(goal['x'], goal['y'])
    dt = cell / speed
    for k in range(int(seconds / dt)):
        free = free_static.copy()
        for m in world['movers']:
            cx, cy = mover_position(m, k * dt)
            free &= np.hypot(px - cx, py - cy) >= m['r'] + ROBOT_R + margin
        moved = here.copy()
        moved[1:] |= here[:-1]
        moved[:-1] |= here[1:]
        moved[:, 1:] |= here[:, :-1]
        moved[:, :-1] |= here[:, 1:]
        here = moved & free
        if here[end]:
            return True
    return False
