"""MPPI: try random command sequences, predict where movers will be, average the cheap ones.

Source: others/ADAPTIVE_HYBRID_ALGORITHM.md, `run_mppi(predict=True)`. The teammate's short version, not Nav2's MPPI.
AdaptiveHybrid uses it to get unstuck.
"""
import numpy as np

from team_controllers.common import Controller, get_carrot


class Mppi(Controller):
    def __init__(self, walls, v_max, w_max):
        super().__init__(walls, v_max, w_max)
        self.rng = np.random.default_rng(42)

    def step(self, t, pose, vel, tracks, wps):
        x, y, th = pose
        v, w = vel
        gx, gy = get_carrot(x, y, wps, 1.45)
        k, steps, dt = 140, 11, 0.20                      # 140 tries of 2.2 s each
        vs = np.clip(v + self.rng.normal(0.15, 0.29, size=(k, steps)), -0.15, self.v_max)
        ws = np.clip(w + self.rng.normal(0.0, 0.92, size=(k, steps)), -self.w_max, self.w_max)
        rx, ry, rth = np.full(k, x), np.full(k, y), np.full(k, th)
        costs = np.zeros(k)
        for si in range(steps):
            rth = rth + ws[:, si] * dt
            rx = rx + vs[:, si] * np.cos(rth) * dt
            ry = ry + vs[:, si] * np.sin(rth) * dt
            ds = self.gap(rx, ry, tracks, (si + 1) * dt)
            costs += np.where(ds < 0.09, 580.0, np.where(ds < 0.36, 20.0 * (0.36 - ds) ** 2, 0.0))
            costs += 0.20 * np.hypot(gx - rx, gy - ry)
        costs += 4.5 * np.hypot(gx - rx, gy - ry)
        wts = np.exp(-(costs - float(np.min(costs))) / 1.8)   # the cheaper a try, the more it counts
        wts /= np.sum(wts) + 1e-12
        return float(np.sum(wts * vs[:, 0])), float(np.sum(wts * ws[:, 0]))
