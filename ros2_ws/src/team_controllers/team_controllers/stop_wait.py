"""StopWait: follow the route with RPP, and stop while a mover is predicted to be just ahead.

Source: others/STOPWAIT_ALGORITHM.md section 1. Not the same as AdaptiveHybrid's WAIT: this looks at every tracked
obstacle, a box from 0.25 m behind to 2.3 m ahead, over 2.5 s.
"""
import math

import numpy as np

from team_controllers.common import R_ROB
from team_controllers.rpp import Rpp


class StopWait(Rpp):
    def step(self, t, pose, vel, tracks, wps):
        command = super().step(t, pose, vel, tracks, wps)
        x, y, th = pose
        hx, hy = math.cos(th), math.sin(th)
        for tr in tracks:
            for tp in np.linspace(0.0, 2.5, 13):
                ox, oy = tr.x + tr.vx * tp, tr.y + tr.vy * tp
                ahead = (ox - x) * hx + (oy - y) * hy
                side = -(ox - x) * hy + (oy - y) * hx
                if -0.25 <= ahead <= 2.3 and abs(side) <= tr.r + R_ROB + 0.35:
                    return 0.0, 0.0
        return command
