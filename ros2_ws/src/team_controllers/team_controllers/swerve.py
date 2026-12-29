"""Swerve: drive around obstacles in one smooth curve.

Tries whole paths instead of single commands: "drive this far left or right of the route, at this speed". Each path is
simulated 4 s ahead, with the movers where they will be by then, and the cheapest one wins. A change of turn rate costs
extra, so the robot tends to keep the curve it is on. Standing still is one of the tries: it stops only when that is
cheaper than every way around. Ours, not the teammate's.
"""
import numpy as np

from team_controllers.common import DT, Controller

OFFSETS = np.linspace(-1.5, 1.5, 15)            # m left (+) or right (-) of the route
SPEEDS = np.array([0.0, 0.15, 0.3, 0.4, 0.5])   # m/s
SHARP = np.array([1.0, 2.5])                    # how hard the path turns towards that line: gently, or in an emergency
AHEAD = 0.9                                     # m along the route to the point a path steers at
STEP, STEPS = 0.2, 20                           # s, and how many of them: 4 s
MAX_TURN_CHANGE = 1.0                           # rad/s^2, the main reason why the curves are smooth
EMERGENCY_TURN_CHANGE = 3.0                     # the same for the sharp paths, for a mover that appears late
KEEP_PATH = 1.0                                 # cost per metre between a path and the one chosen last time (2 s ahead)
MOVER_NEAR = 3.0                                # m: within this, a new route may not change the side of a dodge
BESIDE = 1.5                                    # m: a path or route this close to a mover counts as passing it
GOAL_NEAR = 2.0                                 # m of route left: from here a dodge must not end far past the goal
IMPATIENCE = 0.5                                # what standing still costs extra, per second already stood still (10 s at most)
EMERGENCY_COST = 0.5                            # keeps the sharp paths for when they are needed
MAX_SPEED_CHANGE = 0.8                          # m/s^2
TOO_CLOSE, COMFORT = 0.08, 0.40                 # m of room: below the first counts as a hit, above the second is free


class Swerve(Controller):
    split_movers = True   # two movers that pass close to each other are not one big one
    mover_radius = 0.30   # more than the body (0.25 m): the collision monitor would stop the robot beside a mover

    def __init__(self, walls, v_max, w_max):
        super().__init__(walls, v_max, w_max)
        tries = np.meshgrid(OFFSETS, np.minimum(SPEEDS, v_max), SHARP)
        self.offsets, self.speeds, self.sharp = (a.ravel() for a in tries)
        self.turn_change = np.where(self.sharp > 1.0, EMERGENCY_TURN_CHANGE, MAX_TURN_CHANGE)
        self.v, self.w = 0.0, 0.0                    # the last command; the measured speed is too noisy to start from
        self.route, self.time, self.waited = None, None, 0.0
        self.mode, self.trigger, self.path = 'CRUISE', '', []   # for the demo view

    def step(self, t, pose, vel, tracks, wps):
        if self.time is not None and t - self.time > 0.35:   # another mode drove meanwhile (AdaptiveSwerve): start afresh
            (self.v, self.w), self.path, self.route = vel, [], None
        self.time = t
        self.route = self.choose_route(pose, tracks, wps)
        s, line, left = route_points(self.route, pose[0], pose[1])
        n = len(self.offsets)
        x, y, th = (np.full(n, p) for p in pose)
        v, w = np.full(n, self.v), np.full(n, self.w)
        # shortcut: after a dodge it may stay beside this plan; Nav2 plans again from the robot every second
        cost = 0.3 * np.abs(self.offsets) + EMERGENCY_COST * (self.sharp > 1.0)
        self.waited = min(10.0, self.waited + DT) if self.v < 0.05 else max(0.0, self.waited - DT)
        cost += IMPATIENCE * self.waited * (self.speeds == 0.0)      # or it may stand in front of a narrow gap for ever
        xs, ys, commands = [], [], None
        for k in range(STEPS):
            dt = DT if k == 0 else STEP              # the first step is the command that will be sent
            at = nearest(line, x, y)
            aim = np.minimum(np.searchsorted(s, s[at] + AHEAD), len(s) - 1)
            aside = self.offsets * np.minimum(1.0, (s[-1] - s[at]) / 0.6)    # back on the route just before the goal, not
                                                                             # earlier: a mover may cross it
            gx, gy = line[aim, 0] + aside * left[aim, 0] - x, line[aim, 1] + aside * left[aim, 1] - y
            angle = (np.arctan2(gy, gx) - th + np.pi) % (2 * np.pi) - np.pi
            turn = np.clip(self.sharp * 2.0 * self.speeds * np.sin(angle) / np.maximum(0.4, np.hypot(gx, gy)),
                           -self.w_max, self.w_max)
            behind = np.abs(angle) > 1.4             # the aim is beside or behind the robot: turn round, driving slowly
            turn = np.where(behind, np.sign(angle) * 0.9, turn)
            speed = np.where(behind, np.minimum(self.speeds, 0.1), self.speeds)
            dw = np.clip(turn - w, -self.turn_change * dt, self.turn_change * dt)
            v, w = v + np.clip(speed - v, -MAX_SPEED_CHANGE * dt, MAX_SPEED_CHANGE * dt), w + dw
            if commands is None:
                commands = v, w
            th = th + w * dt
            x, y = x + v * np.cos(th) * dt, y + v * np.sin(th) * dt
            xs.append(x)
            ys.append(y)
            later = DT + k * STEP
            room = self.gap(x, y, tracks, later)
            danger = np.where(room < TOO_CLOSE, 25.0 + 100.0 * np.maximum(0.0, TOO_CLOSE - room),
                              np.where(room < COMFORT, 6.0 * (COMFORT - room) ** 2, 0.0))
            cost += danger / (1.0 + 0.4 * later)     # the further ahead, the less certain
            cost += 0.4 * np.abs(dw) + 0.05 * np.abs(w) * dt
        to_go = s[-1] - s[nearest(line, x, y)]                  # what is left of the route
        if s[-1] - s[0] < GOAL_NEAR:                            # beside or behind the goal that is 0, so count the way back too
            to_go = np.maximum(to_go, np.hypot(line[-1, 0] - x, line[-1, 1] - y))
        cost += 2.5 * to_go
        if self.path:
            cost += KEEP_PATH * np.hypot(xs[10] - self.path[10][0], ys[10] - self.path[10][1])
        best = int(np.argmin(cost))
        self.v, self.w = float(commands[0][best]), float(commands[1][best])
        self.path = [(float(a[best]), float(b[best])) for a, b in zip(xs, ys)]
        self.describe(self.offsets[best], self.speeds[best])
        return self.v, self.w

    def choose_route(self, pose, tracks, wps):
        """Nav2's newest route, unless it passes a mover on the other side than the dodge that has begun.

        Nav2 plans around a mover as if it stood still, so its route can jump from one side to the other every second."""
        old = self.route
        if not old or not self.path or old[-1] != wps[-1] or not any(self.changes_side(pose, tr, wps) for tr in tracks):
            return wps
        _, line, _ = route_points(old, pose[0], pose[1])
        far = np.hypot(line[0, 0] - pose[0], line[0, 1] - pose[1]) > OFFSETS[-1]
        blocked = np.any(self.walls(line[:80, 0], line[:80, 1]) < 0.25)
        return wps if far or blocked else old

    def changes_side(self, pose, tr, wps):
        x, y = tr.x - pose[0], tr.y - pose[1]
        if np.hypot(x, y) > MOVER_NEAR:
            return False
        path, route = np.array(self.path), route_points(wps, pose[0], pose[1])[1]
        later = DT + STEP * np.arange(len(path))[:, None]
        past = path - ((tr.x, tr.y) + later * (tr.vx, tr.vy))        # the chosen path, seen from the moving mover
        plan = route - (tr.x, tr.y)
        a, b = (q[np.argmin(np.hypot(q[:, 0], q[:, 1]))] for q in (past, plan))
        left_a, left_b = x * a[1] - y * a[0], x * b[1] - y * b[0]    # > 0: passes it on the left
        return left_a * left_b < 0 and np.hypot(*a) < BESIDE and 0.1 < np.hypot(*b) < BESIDE

    def describe(self, offset, speed):
        if speed == 0.0:
            self.mode, self.trigger = 'STOP', 'no better way around'
        elif abs(offset) > 0.3:
            self.mode, self.trigger = 'SWERVE', f"{abs(offset):.1f} m to the {'left' if offset > 0 else 'right'} of the plan"
        else:
            self.mode, self.trigger = 'CRUISE', ''


def nearest(line, x, y):
    return np.argmin((x[:, None] - line[:, 0]) ** 2 + (y[:, None] - line[:, 1]) ** 2, axis=1)


def route_points(wps, x, y, step=0.05, length=6.0):
    """The route from the point nearest to (x, y) on, as points `step` apart: distance along it, points, unit vectors to the left."""
    p = np.asarray(wps, float)
    s = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))))
    at = np.arange(0.0, s[-1] + step, step)
    start = np.argmin((np.interp(at, s, p[:, 0]) - x) ** 2 + (np.interp(at, s, p[:, 1]) - y) ** 2)
    at = at[start:start + int(length / step) + 1]
    line = np.column_stack((np.interp(at, s, p[:, 0]), np.interp(at, s, p[:, 1])))
    i, last = np.arange(len(at)), len(at) - 1
    d = line[np.minimum(i + 8, last)] - line[np.maximum(i - 8, 0)]     # direction over 0.8 m: the route is jagged
    d /= np.maximum(1e-6, np.hypot(d[:, 0], d[:, 1]))[:, None]
    return at, line, np.column_stack((-d[:, 1], d[:, 0]))
