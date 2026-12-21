"""RPP: steer at a point just ahead on the route, slower in curves and near obstacles.

Source: others/ADAPTIVE_HYBRID_ALGORITHM.md, `run_rpp`. The teammate's short version, not Nav2's RPP.
Used inside AdaptiveHybrid and StopWait.
"""
import math

import numpy as np

from team_controllers.common import Controller, get_carrot, wrap_angle


class Rpp(Controller):
    def step(self, t, pose, vel, tracks, wps):
        x, y, th = pose
        dg = math.hypot(wps[-1][0] - x, wps[-1][1] - y)
        gx, gy = get_carrot(x, y, wps, 0.42)
        alpha = wrap_angle(math.atan2(gy - y, gx - x) - th)
        ld = max(0.25, math.hypot(gx - x, gy - y))
        if abs(alpha) > 1.1:                              # facing the wrong way: turn on the spot
            return 0.0, math.copysign(min(self.w_max, 1.8 * abs(alpha)), alpha)
        curv = 2.0 * math.sin(alpha) / ld
        vr = self.v_max / max(1.0, abs(curv) * 0.9)
        ts = np.linspace(0.1, 0.85, 8)                    # look at the next 0.85 s of this arc
        px = x + vr * ts * np.cos(th + 0.5 * vr * curv * ts)
        py = y + vr * ts * np.sin(th + 0.5 * vr * curv * ts)
        room = float(np.min(self.gap(px, py, tracks, 0.0, predict=False)))
        if room < 0.12:
            vr = 0.0
        elif room < 0.48:
            vr *= max(0.15, (room - 0.12) / 0.36)
        v = min(vr, dg * 2.0)
        return v, max(-self.w_max, min(self.w_max, v * curv))
