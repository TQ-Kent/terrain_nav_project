"""AdaptiveHybrid: choose one of four behaviours each control step.

Source: others/ADAPTIVE_HYBRID_ALGORITHM.md section 1, with three changes of ours: the radius against movers, when to
wait, and VO in narrow places (docs/CONTROLLERS.md says why). This file is only the choice; the behaviours are
rpp.py (follow the route), vo_ttc.py (dodge) and mppi.py (get unstuck); waiting is just (0, 0).
"""
import math

import numpy as np

from team_controllers.common import GOAL_TOL, R_BODY, Controller
from team_controllers.mppi import Mppi
from team_controllers.rpp import Rpp
from team_controllers.vo_ttc import VoTtc

NARROW = 0.65         # m to the nearest wall: closer than this RPP slows down (0.48 m of room + R_ROB)
WAIT_ROOM = 0.20      # m, wait if driving on would bring a mover closer than this


class AdaptiveHybrid(Controller):
    def __init__(self, walls, v_max, w_max):
        super().__init__(walls, v_max, w_max)
        self.rpp, self.vo, self.mppi = (kind(walls, v_max, w_max) for kind in (Rpp, VoTtc, Mppi))
        self.use_mover_radius(R_BODY)   # the teammate's code uses 0.17: too small, Nav2 then stops the robot in a mover's way
        self.mode, self.until, self.stuck = 'RPP', 0.0, 0
        self.narrow, self.must_wait = NARROW, self.driving_on_is_too_close
        self.trigger, self.reason = '', ''   # why the mode was chosen, shown by the demo
        self.cause, self.suspect = None, None   # the mover behind it

    def use_mover_radius(self, radius):
        for controller in (self, self.rpp, self.vo, self.mppi):
            controller.mover_radius = radius

    def request(self, pose, tracks):
        """'VO', 'WAIT' or None, from the tracked obstacles."""
        x, y, _ = pose
        req = None
        for tr in tracks:
            d_tr = math.hypot(tr.x - x, tr.y - y)
            v_tr = math.hypot(tr.vx, tr.vy)
            if d_tr < 6.5 and v_tr > 0.12:
                rx, ry = tr.x - x, tr.y - y
                v2 = tr.vx * tr.vx + tr.vy * tr.vy + 1e-9
                tcpa = max(0.0, min(4.0, -(rx * tr.vx + ry * tr.vy) / v2))     # time of closest approach
                cpa = math.hypot(rx + tr.vx * tcpa, ry + tr.vy * tcpa) - tr.r - self.mover_radius
                if (v_tr > 0.80 and d_tr < 5.5) or (cpa < 0.48 and tcpa > 0.05):
                    self.suspect = tr
                    self.reason = f'mover {d_tr:.1f} m away, {v_tr:.2f} m/s, closest approach {cpa:.2f} m in {tcpa:.1f} s'
                    return 'VO'                                                # fast, or on a collision course
                if self.must_wait(pose, tr):
                    self.suspect = tr
                    self.reason = f'mover {d_tr:.1f} m away is in the way'
                    req = 'WAIT'
        return req

    def driving_on_is_too_close(self, pose, tr):
        """Would the robot, driving straight on at full speed, come too close to this mover ahead of it?"""
        x, y, th = pose
        tp = np.linspace(0.0, 2.8, 15)
        far = self.v_max * tp
        gaps = np.hypot(tr.x + tr.vx * tp - x - far * math.cos(th), tr.y + tr.vy * tp - y - far * math.sin(th))
        ahead = (tr.x - x) * math.cos(th) + (tr.y - y) * math.sin(th) > 0.0
        return ahead and gaps.min() - tr.r - self.mover_radius < WAIT_ROOM

    def crosses_ahead(self, pose, tr):
        """The teammate's rule: the mover will be in a box ahead. It also waits for movers the robot would never meet."""
        x, y, th = pose
        tp = np.linspace(0.0, 2.8, 15)
        ox, oy = tr.x + tr.vx * tp - x, tr.y + tr.vy * tp - y
        ahead = ox * math.cos(th) + oy * math.sin(th)
        side = -ox * math.sin(th) + oy * math.cos(th)
        return bool(np.any((0.65 <= ahead) & (ahead <= 2.8) & (np.abs(side) <= tr.r + self.mover_radius + 0.40)))

    def step(self, t, pose, vel, tracks, wps):
        req = self.request(pose, tracks)
        if req == 'VO':
            self.mode, self.until, self.trigger, self.cause = 'VO', t + 1.0, self.reason, self.suspect
        elif req == 'WAIT' and self.mode != 'VO':
            self.mode, self.until, self.trigger, self.cause = 'WAIT', t + 0.3, self.reason, self.suspect
        elif t >= self.until:
            self.mode, self.trigger, self.cause = 'RPP', '', None

        args = (t, pose, vel, tracks, wps)
        if self.mode == 'VO':
            return self.vo.step(*args)
        if self.mode == 'WAIT':
            return 0.0, 0.0
        if self.mode == 'MPPI':
            return self.mppi.step(*args)
        if self.walls(pose[0], pose[1]) < self.narrow:          # RPP would brake for the walls here, down to a stop
            self.trigger = 'narrow place'
            return self.vo.step(*args)
        self.trigger = ''
        v, w = self.rpp.step(*args)
        dg = math.hypot(wps[-1][0] - pose[0], wps[-1][1] - pose[1])
        if v < 0.03 and dg > GOAL_TOL and abs(w) < 0.25:       # stuck twice in a row: let MPPI try for 2.5 s
            self.stuck += 1
            if self.stuck >= 2:
                self.mode, self.until = 'MPPI', t + 2.5
                self.trigger, self.cause = 'RPP stalled twice', None
                return self.mppi.step(*args)
        else:
            self.stuck = 0
        return v, w
