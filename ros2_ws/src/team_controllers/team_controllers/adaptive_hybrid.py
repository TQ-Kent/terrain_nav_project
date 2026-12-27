"""AdaptiveHybrid: choose one of four behaviours each control step.

Source: others/ADAPTIVE_HYBRID_ALGORITHM.md section 1. This file is only the choice; the behaviours are
rpp.py (follow the route), vo_ttc.py (dodge) and mppi.py (get unstuck); waiting is just (0, 0).
"""
import math

import numpy as np

from team_controllers.common import GOAL_TOL, R_ROB, Controller
from team_controllers.mppi import Mppi
from team_controllers.rpp import Rpp
from team_controllers.vo_ttc import VoTtc


class AdaptiveHybrid(Controller):
    def __init__(self, walls, v_max, w_max):
        super().__init__(walls, v_max, w_max)
        self.rpp, self.vo, self.mppi = (kind(walls, v_max, w_max) for kind in (Rpp, VoTtc, Mppi))
        self.mode, self.until, self.stuck = 'RPP', 0.0, 0
        self.trigger, self.reason = '', ''   # why the mode was chosen, shown by the demo

    def request(self, pose, tracks):
        """'VO', 'WAIT' or None, from the tracked obstacles."""
        x, y, th = pose
        hx, hy = math.cos(th), math.sin(th)
        req = None
        for tr in tracks:
            d_tr = math.hypot(tr.x - x, tr.y - y)
            v_tr = math.hypot(tr.vx, tr.vy)
            if d_tr < 6.5 and v_tr > 0.12:
                rx, ry = tr.x - x, tr.y - y
                v2 = tr.vx * tr.vx + tr.vy * tr.vy + 1e-9
                tcpa = max(0.0, min(4.0, -(rx * tr.vx + ry * tr.vy) / v2))     # time of closest approach
                cpa = math.hypot(rx + tr.vx * tcpa, ry + tr.vy * tcpa) - tr.r - R_ROB
                if (v_tr > 0.80 and d_tr < 5.5) or (cpa < 0.48 and tcpa > 0.05):
                    self.reason = f'mover {d_tr:.1f} m away, {v_tr:.2f} m/s, closest approach {cpa:.2f} m in {tcpa:.1f} s'
                    return 'VO'                                                # fast, or on a collision course
                for tp in np.linspace(0.0, 2.8, 15):
                    ox, oy = tr.x + tr.vx * tp, tr.y + tr.vy * tp
                    ahead = (ox - x) * hx + (oy - y) * hy
                    side = -(ox - x) * hy + (oy - y) * hx
                    if 0.65 <= ahead <= 2.8 and abs(side) <= tr.r + R_ROB + 0.40:
                        self.reason = f'mover {d_tr:.1f} m away crosses ahead within {tp:.1f} s'
                        req = 'WAIT'                                           # slow, about to cross ahead
                        break
        return req

    def step(self, t, pose, vel, tracks, wps):
        req = self.request(pose, tracks)
        if req == 'VO':
            self.mode, self.until, self.trigger = 'VO', t + 1.0, self.reason
        elif req == 'WAIT' and self.mode != 'VO':
            self.mode, self.until, self.trigger = 'WAIT', t + 0.3, self.reason
        elif t >= self.until:
            self.mode, self.trigger = 'RPP', ''

        args = (t, pose, vel, tracks, wps)
        if self.mode == 'VO':
            return self.vo.step(*args)
        if self.mode == 'WAIT':
            return 0.0, 0.0
        if self.mode == 'MPPI':
            return self.mppi.step(*args)
        v, w = self.rpp.step(*args)
        dg = math.hypot(wps[-1][0] - pose[0], wps[-1][1] - pose[1])
        if v < 0.03 and dg > GOAL_TOL and abs(w) < 0.25:       # stuck twice in a row: let MPPI try for 2.5 s
            self.stuck += 1
            if self.stuck >= 2:
                self.mode, self.until = 'MPPI', t + 2.5
                self.trigger = 'RPP stalled twice'
                return self.mppi.step(*args)
        else:
            self.stuck = 0
        return v, w
