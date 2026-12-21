"""VO/TTC: try many (speed, turn) pairs, predict where movers will be, avoid the pairs that would hit one.

Source: others/VO_TTC_ALGORITHM.md, `run_vo`. VO = velocity obstacle, TTC = time to collision.
Also AdaptiveHybrid's dodging behaviour.
"""
import numpy as np

from team_controllers.common import A_MAX, DT, Controller, get_carrot

MAX_REVERSE = 0.25   # m/s


class VoTtc(Controller):
    def __init__(self, walls, v_max, w_max):
        super().__init__(walls, v_max, w_max)
        v, w = np.meshgrid(np.linspace(-MAX_REVERSE, v_max, 11), np.linspace(-w_max, w_max, 19))
        self.vs, self.ws = v.ravel(), w.ravel()

    def step(self, t, pose, vel, tracks, wps):
        x, y, th = pose
        v, w = vel
        gx, gy = get_carrot(x, y, wps, 1.55)
        # only the pairs the robot can reach in one control step
        dv, dw = A_MAX * DT, 3.6 * DT
        mask = ((self.vs >= max(-MAX_REVERSE, v - dv)) & (self.vs <= min(self.v_max, v + dv)) &
                (self.ws >= max(-self.w_max, w - dw)) & (self.ws <= min(self.w_max, w + dw)))
        vs, ws = self.vs[mask], self.ws[mask]
        if len(vs) == 0:
            return 0.0, 0.0
        n = len(vs)
        rx, ry, rth = np.full(n, x), np.full(n, y), np.full(n, th)
        md, ttc = np.full(n, 1e9), np.full(n, 10.0)
        for si in range(1, 14):                           # 2.6 s ahead
            tp = si * 0.20
            rth = rth + ws * 0.20
            rx = rx + vs * np.cos(rth) * 0.20
            ry = ry + vs * np.sin(rth) * 0.20
            ds = self.gap(rx, ry, tracks, tp)
            ttc = np.where((ds < 0.09) & (ttc > tp), tp, ttc)
            md = np.minimum(md, ds)
        cost = (2.4 * np.hypot(gx - rx, gy - ry)                          # get closer to the route
                + np.where(ttc < 2.6, 90.0 / np.maximum(0.1, ttc), 0.0)   # do not hit anything soon
                + np.where(md < 0.30, 3.8 * (0.30 - md), 0.0)             # keep some room
                - 0.52 * vs)                                              # prefer driving forward
        b = int(np.argmin(cost))
        return float(vs[b]), float(ws[b])
