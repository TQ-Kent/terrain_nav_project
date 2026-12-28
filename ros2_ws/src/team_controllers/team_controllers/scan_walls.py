"""Walls and moving obstacles from the lidar alone: no map and no true position.

The controllers ask `walls(x, y)` for the distance to the nearest fixed obstacle (like `common.Walls`, which reads it from
the map). A lidar point is on a moving object when it is new there (it did not stay in place for the last `WINDOW`
seconds) and something shows that it arrived: an earlier beam passed through that spot, or a tracked mover is there.
A point that is only new because something hid it before is a wall. The rest is fixed. Points must be given in the odom
frame, so a moving robot does not make the walls look as if they move.
"""
from collections import deque

import numpy as np
from scipy.spatial import cKDTree

CELL = 0.08         # m, a point is "in the same place" when it falls in a cell that was seen occupied before
WINDOW = 2.0        # s, how far back we look
SHARE = 0.7         # fraction of the scans in the window that must have seen the cell occupied
JUMP = 0.35         # m, neighbouring points closer than this belong to one object (as in the tracker)
MARGIN = 0.10       # m, a beam must have gone this much further than a spot to show that it was empty
FAR = 10.0          # m, distance reported when there are no fixed points at all


class ScanWalls:
    def __init__(self):
        self.history = deque()     # (time, set of occupied cells, lidar x, y, angle of beam 0, ranges), one per scan
        self.tree = None

    def update(self, t, xs, ys, lidar, ranges, tracks=()):
        """Takes one scan; returns True for each point that is on a moving object.

        xs, ys: the points that hit something, in beam order; lidar: its (x, y, angle of the first beam);
        ranges: all beams of one full turn, the lidar's maximum where nothing was hit; tracks: the movers known so far."""
        cells = np.floor(np.column_stack((xs, ys)) / CELL).astype(int)
        keys = [tuple(c) for c in cells]
        while self.history and t - self.history[0][0] > WINDOW:
            self.history.popleft()
        if not self.history or t - self.history[0][0] < 0.75 * WINDOW:
            moving = np.zeros(len(keys), bool)      # too little history: take everything as fixed
        else:
            seen = np.array([sum(k in scan[1] for scan in self.history) for k in keys], float)
            new = seen < SHARE * len(self.history)
            arrived = self.was_empty(xs, ys)
            for tr in tracks:
                arrived |= np.hypot(xs - tr.x, ys - tr.y) < tr.r + MARGIN
            moving = self.whole_objects(xs, ys, new, arrived)
        self.history.append((t, set(keys), *lidar, ranges))
        fixed = ~moving
        self.tree = cKDTree(np.column_stack((xs[fixed], ys[fixed]))) if fixed.any() else None
        return moving

    def was_empty(self, xs, ys):
        """True for each point that a beam of an earlier scan passed through."""
        empty = np.zeros(len(xs), bool)
        for _, _, lx, ly, first, ranges in self.history:
            n = len(ranges)
            beam = np.round((np.arctan2(ys - ly, xs - lx) - first) / (2 * np.pi) * n).astype(int)
            # the neighbours too: a beam just past an edge says nothing about the edge
            reach = np.min([ranges[(beam + k) % n] for k in (-1, 0, 1)], axis=0)
            empty |= reach > np.hypot(xs - lx, ys - ly) + MARGIN
        return empty

    @staticmethod
    def whole_objects(xs, ys, new, arrived):
        """Judges neighbouring points together: the sides of a moving circle look fixed one by one.

        When fewer than half arrived, the rest may be a wall that a mover is passing: then only the arrived points move."""
        out = new & arrived
        start = 0
        for i in range(1, len(xs) + 1):
            if i == len(xs) or np.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) > JUMP:
                if new[start:i].any() and arrived[start:i].mean() >= 0.5:
                    out[start:i] = True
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
