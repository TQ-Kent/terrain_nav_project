"""Walls and moving obstacles from the lidar alone: no map and no true position.

The controllers ask `walls(x, y)` for the distance to the nearest fixed obstacle (like `common.Walls`, which reads it from
the map). Here the fixed obstacles are the lidar points that stayed in the same place for the last `WINDOW` seconds;
the points that did not are handed to the tracker as moving obstacles. Points must be given in the odom frame, so a
moving robot does not make the walls look as if they move.
"""
from collections import deque

import numpy as np
from scipy.spatial import cKDTree

CELL = 0.08         # m, a point is "in the same place" when it falls in a cell that was seen occupied before
WINDOW = 2.0        # s, how far back we look
SHARE = 0.7         # fraction of the scans in the window that must have seen the cell occupied
JUMP = 0.35         # m, neighbouring points closer than this belong to one object (as in the tracker)
FAR = 10.0          # m, distance reported when there are no fixed points at all


class ScanWalls:
    def __init__(self):
        self.history = deque()     # (time, set of occupied cells), one per scan
        self.tree = None

    def update(self, t, xs, ys):
        """Takes one scan (points in beam order, odom frame); returns True for each point that is on a moving object."""
        cells = np.floor(np.column_stack((xs, ys)) / CELL).astype(int)
        keys = [tuple(c) for c in cells]
        while self.history and t - self.history[0][0] > WINDOW:
            self.history.popleft()
        if not self.history or t - self.history[0][0] < 0.75 * WINDOW:
            moving = np.zeros(len(keys), bool)      # too little history: take everything as fixed
        else:
            seen = np.array([sum(k in cells_seen for _, cells_seen in self.history) for k in keys], float)
            moving = seen < SHARE * len(self.history)
        # shortcut: a moving object split by the first/last beam is two runs, each judged alone
        moving = self.whole_objects(xs, ys, moving)
        self.history.append((t, set(keys)))
        fixed = ~moving
        self.tree = cKDTree(np.column_stack((xs[fixed], ys[fixed]))) if fixed.any() else None
        return moving

    @staticmethod
    def whole_objects(xs, ys, moving):
        """An object is moving when most of its points are: the sides of a moving circle look fixed one by one."""
        out = moving.copy()
        start = 0
        for i in range(1, len(xs) + 1):
            if i == len(xs) or np.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) > JUMP:
                out[start:i] = moving[start:i].mean() >= 0.5
                start = i
        return out

    def __call__(self, x, y):
        if self.tree is None:
            return np.full(np.shape(x), FAR)
        d, _ = self.tree.query(np.column_stack((np.ravel(x), np.ravel(y))), distance_upper_bound=FAR)
        return np.minimum(d, FAR).reshape(np.shape(x))

    def gradient(self, x, y, eps=0.05):
        """Direction away from the nearest fixed point."""
        gx = (self(x + eps, y) - self(x - eps, y)) / (2 * eps)
        gy = (self(x, y + eps) - self(x, y - eps)) / (2 * eps)
        return float(gx), float(gy)
