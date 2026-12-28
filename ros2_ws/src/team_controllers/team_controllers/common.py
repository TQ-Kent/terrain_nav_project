"""What every controller here shares: the constants, the point to steer at, and the room around the robot.

Source: the teammate's files in others/ (*_ALGORITHM.md), section "Geometry & Path Lookahead Helpers" and
`dist_rollout`. A controller gets the robot's pose (x, y, heading), its speed (v, turn rate), the tracked obstacles
and the route, and returns the command (speed, turn rate).
"""
import math

import numpy as np

from terrain_nav_bringup import scenario

R_ROB = 0.17          # m, robot radius the teammate used
R_BODY = 0.25         # m, from the wheel axle to the rear corners: a circle that holds the whole body
A_MAX = 1.5           # m/s^2
DT = 0.10             # s, control period
GOAL_TOL = 0.30       # m, "not there yet"


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def get_carrot(x, y, wps, la):
    """The point `la` metres further along the route than the point nearest to the robot."""
    bi = 0
    bt = 0.0
    bd = 1e9
    for i in range(len(wps) - 1):
        ax, ay = wps[i]
        bx, by = wps[i + 1]
        vx, vy = bx - ax, by - ay
        l2 = vx * vx + vy * vy
        t = 0.0 if l2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / l2))
        d = math.hypot(x - (ax + t * vx), y - (ay + t * vy))
        if d < bd:
            bd, bi, bt = d, i, t
    rem = la
    i = bi
    ax, ay = wps[i]
    bx, by = wps[i + 1]
    cx, cy = ax + bt * (bx - ax), ay + bt * (by - ay)
    while i < len(wps) - 1:
        bx, by = wps[i + 1]
        seg = math.hypot(bx - cx, by - cy)
        if seg >= rem:
            return (bx, by) if seg < 1e-9 else (cx + (bx - cx) * rem / seg, cy + (by - cy) * rem / seg)
        rem -= seg
        i += 1
        cx, cy = bx, by
    return wps[-1]


class Walls:
    """The known map as a grid of distances to the nearest obstacle [row = y, column = x]."""

    def __init__(self, dist, x_min, y_min, resolution=0.05):
        self.dist, self.x_min, self.y_min, self.resolution = dist, x_min, y_min, resolution
        self.grad_y, self.grad_x = np.gradient(dist, resolution)   # points away from the obstacle

    @classmethod
    def from_world(cls, world):
        return cls(*scenario.grid(world))

    def cell(self, x, y):
        col = np.clip((np.subtract(x, self.x_min) / self.resolution).astype(np.int32), 0, self.dist.shape[1] - 1)
        row = np.clip((np.subtract(y, self.y_min) / self.resolution).astype(np.int32), 0, self.dist.shape[0] - 1)
        return row, col

    def __call__(self, x, y):
        return self.dist[self.cell(x, y)]

    def gradient(self, x, y):
        cell = self.cell(x, y)
        return float(self.grad_x[cell]), float(self.grad_y[cell])


class Controller:
    """Base class: every controller has step(t, pose, vel, tracks, wps) -> (speed, turn rate)."""

    mover_radius = R_ROB   # the robot's radius against moving obstacles; walls always use R_ROB (docs/MPPI.md: 0.25 froze more)

    split_movers = False      # tell apart movers that pass close to each other (tracker.py)

    def __init__(self, walls, v_max, w_max):
        self.walls, self.v_max, self.w_max = walls, v_max, w_max

    def gap(self, rx, ry, tracks, tp, predict=True):
        """Room left for a robot at each point, with the obstacles where they will be after tp seconds."""
        md = self.walls(rx, ry) - R_ROB
        for tr in tracks:
            ox = tr.x + (tr.vx * tp if predict else 0.0)
            oy = tr.y + (tr.vy * tp if predict else 0.0)
            md = np.minimum(md, np.hypot(rx - ox, ry - oy) - tr.r - self.mover_radius)
        return md
