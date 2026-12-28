"""Finds moving obstacles in the lidar points and estimates their speed.

Source: others/ADAPTIVE_HYBRID_ALGORITHM.md section 4 (`TrackedObs`, `LidarClusterTracker`); the same code is in the
other four files. Neighbouring points are one obstacle; a Kalman filter follows each one.
"""
import math

import numpy as np


HOLLOW = 0.04          # m, how deep the hollow between two objects must be


class TrackedObs:
    """One obstacle: Kalman filter on [x, y, vx, vy]."""

    def __init__(self, x, y, r):
        self.s = np.array([x, y, 0.0, 0.0])
        self.P = np.diag([0.04, 0.04, 4.0, 4.0])
        self.r = max(0.18, r)
        self.age = 1
        self.missed = 0

    def predict(self, dt):
        f = np.array([[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)
        q = np.diag([0.01 * dt, 0.01 * dt, 1.5 * dt, 1.5 * dt])
        self.s = f @ self.s
        self.P = f @ self.P @ f.T + q
        self.missed += 1

    def update(self, mx, my, mr):
        h = np.array([[1, 0, 0, 0], [0, 1, 0, 0]], dtype=float)
        y = np.array([mx, my]) - h @ self.s
        s = h @ self.P @ h.T + np.diag([0.008, 0.008])
        k = self.P @ h.T @ np.linalg.inv(s)
        self.s = self.s + k @ y
        self.P = (np.eye(4) - k @ h) @ self.P
        self.r = 0.7 * self.r + 0.3 * max(0.18, mr)
        self.age += 1
        self.missed = 0

    x = property(lambda self: float(self.s[0]))
    y = property(lambda self: float(self.s[1]))
    vx = property(lambda self: float(self.s[2]) if self.age >= 2 else 0.0)
    vy = property(lambda self: float(self.s[3]) if self.age >= 2 else 0.0)


def split_at_hollows(p):
    """Cuts a row of points (x, y), in beam order, where two round objects meet. Ours, not the teammate's.

    Seen from the lidar a round object bulges towards it, so no point lies behind a line between two others.
    shortcut: a hollow object (a chair, two legs) becomes two movers; fine for the round movers used here."""
    if len(p) < 4:
        return [p]
    a, b = p[:, None, None], p[None, :, None]
    line = b - a
    behind = (line[..., 1] * (p - a)[..., 0] - line[..., 0] * (p - a)[..., 1]) / np.maximum(1e-6, np.hypot(line[..., 0], line[..., 1]))
    i = np.arange(len(p))
    between = (i[:, None, None] < i) & (i < i[:, None])
    depth = np.where(between, behind, 0.0).max(axis=(0, 1))       # of each point, behind the worst line
    cut = int(np.argmax(depth))
    if depth[cut] < HOLLOW or cut < 2 or len(p) - cut < 2:
        return [p]
    return split_at_hollows(p[:cut]) + split_at_hollows(p[cut:])


class Tracker:
    def __init__(self, jump_dist=0.35, gate_dist=0.80, split=False):
        self.jump_dist = jump_dist     # m: points closer than this belong to one obstacle
        self.gate_dist = gate_dist     # m: furthest an obstacle can move between two scans
        self.split = split             # tell apart movers that pass close to each other
        self.tracks = []

    def step(self, rx, ry, xs, ys, dt):
        """rx, ry: the lidar; xs, ys: the points that are not on the map, in beam order."""
        for tr in self.tracks:
            tr.predict(dt)

        def near(i, j):
            return math.hypot(xs[i] - xs[j], ys[i] - ys[j]) <= self.jump_dist

        clusters = []
        if len(xs) >= 2:
            cur = [0]
            for i in range(1, len(xs)):
                if near(i, i - 1):
                    cur.append(i)
                else:
                    if len(cur) >= 2:
                        clusters.append(cur)
                    cur = [i]
            if len(cur) >= 2:
                clusters.append(cur)
            # the last beam and the first are neighbours
            if len(clusters) >= 2 and near(clusters[0][0], clusters[-1][-1]):
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()

        groups = [np.column_stack((xs[idx], ys[idx])) for idx in clusters]
        if self.split:
            groups = [part for g in groups for part in split_at_hollows(g)]
        meas = []
        for p in groups:
            cx, cy = float(np.mean(p[:, 0])), float(np.mean(p[:, 1]))
            span = math.hypot(float(p[-1, 0] - p[0, 0]), float(p[-1, 1] - p[0, 1]))
            r = max(0.18, min(0.55, 0.55 * span))
            # the lidar sees only the front, so the centre is further away
            dx, dy = cx - rx, cy - ry
            d = math.hypot(dx, dy) + 1e-6
            meas.append((cx + 0.5 * r * dx / d, cy + 0.5 * r * dy / d, r))

        used = set()
        for tr in self.tracks:
            best_j, best_d = -1, self.gate_dist
            for j, (mx, my, _) in enumerate(meas):
                d = math.hypot(mx - tr.x, my - tr.y)
                if j not in used and d < best_d:
                    best_j, best_d = j, d
            if best_j >= 0:
                tr.update(*meas[best_j])
                used.add(best_j)
        self.tracks += [TrackedObs(*m) for j, m in enumerate(meas) if j not in used]
        self.tracks = [tr for tr in self.tracks if tr.missed <= 5]   # forget after 0.5 s unseen
        return self.tracks
