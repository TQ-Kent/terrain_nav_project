"""APF (potential field): the route pulls the robot, obstacles push it away; drive along the sum.

Source: others/APF_ALGORITHM.md sections 1 and 2. It uses where obstacles are now, not where they will be, and it can
get stuck where the pushes cancel the pull.
"""
import math

from team_controllers.common import R_ROB, Controller, get_carrot, wrap_angle


class Apf(Controller):
    def step(self, t, pose, vel, tracks, wps):
        x, y, th = pose
        gx, gy = get_carrot(x, y, wps, 1.25)
        dn = math.hypot(gx - x, gy - y) + 1e-6
        fx, fy = 1.8 * (gx - x) / dn, 1.8 * (gy - y) / dn          # pull towards the route

        d_wall = float(self.walls(x, y)) - R_ROB                   # push away from the map's walls
        if 1e-3 < d_wall < 0.85:
            wx, wy = self.walls.gradient(x, y)
            gn = math.hypot(wx, wy) + 1e-6
            m = min(8.0, 0.42 * (1.0 / d_wall - 1.0 / 0.85) / (d_wall * d_wall))
            fx += m * (wx / gn)
            fy += m * (wy / gn)

        for tr in tracks:                                          # push away from tracked obstacles
            dxo, dyo = x - tr.x, y - tr.y
            dist = math.hypot(dxo, dyo)
            d = dist - tr.r - R_ROB
            if 1e-3 < d < 1.2 and dist > 1e-6:
                m = min(10.0, 0.7 * (1.0 / d - 1.0 / 1.2) / (d * d))
                fx += m * dxo / dist
                fy += m * dyo / dist

        if math.hypot(fx, fy) < 0.08:
            return 0.0, 0.0
        err = wrap_angle(math.atan2(fy, fx) - th)
        v = self.v_max * max(0.0, math.cos(err)) if abs(err) < 1.2 else 0.0
        return v, max(-self.w_max, min(self.w_max, 2.2 * err))
