"""VFH+: look in 72 directions, pick a free one that points towards the route.

Source: others/VFH_PLUS_ALGORITHM.md sections 1 and 2. It uses where obstacles are now, not where they will be.
"""
import math

import numpy as np

from team_controllers.common import Controller, get_carrot, wrap_angle

ANGLES = np.linspace(-math.pi, math.pi, 72, endpoint=False)   # 5 degrees apart
RADII = np.linspace(0.20, 1.60, 8)                             # m, where each direction is checked


class Vfh(Controller):
    def step(self, t, pose, vel, tracks, wps):
        x, y, th = pose
        gx, gy = get_carrot(x, y, wps, 1.25)
        goal_th = math.atan2(gy - y, gx - x)
        px = x + np.outer(np.cos(ANGLES), RADII)
        py = y + np.outer(np.sin(ANGLES), RADII)
        ds = self.gap(px.ravel(), py.ravel(), tracks, 0.0, predict=False).reshape(72, 8)
        blocked = ds < 0.08
        first = np.argmax(blocked, axis=1)
        free = np.where(np.any(blocked, axis=1), RADII[first] - 0.20, 1.60)   # free distance per direction
        valid = free >= 0.30
        if not np.any(valid):
            return 0.0, self.w_max * 0.6                                      # nowhere to go: turn and look
        to_goal = np.abs((ANGLES - goal_th + math.pi) % (2 * math.pi) - math.pi)
        to_turn = np.abs((ANGLES - th + math.pi) % (2 * math.pi) - math.pi)
        scores = np.where(valid, 2.0 * to_goal + 0.4 * to_turn - 0.6 * free, 1e9)
        best = int(np.argmin(scores))
        err = wrap_angle(float(ANGLES[best]) - th)
        v = self.v_max * min(1.0, float(free[best]) / 0.85) * max(0.0, math.cos(err)) if abs(err) < 1.0 else 0.0
        return v, max(-self.w_max, min(self.w_max, 2.5 * err))
