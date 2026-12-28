#!/usr/bin/env python3
"""Does ros2_ws/src/team_controllers give the same commands as the teammate's code?

    python3 tools/check_against_teammate.py        # after sourcing ros2_ws/install/setup.bash

Takes the code blocks out of others/*_ALGORITHM.md, runs them and our files on the same random situations (pose, route,
walls, obstacles) and compares speed and turn. The teammate's files are not in git, so this needs a copy of others/.
"""
import math
import os
import re
import sys
import textwrap
from types import SimpleNamespace

import numpy as np

from team_controllers.common import R_ROB, Walls
from team_controllers.node import CONTROLLERS
from team_controllers.tracker import Tracker

OTHERS = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'others')
# our name -> (their file, their name in the dispatch code)
FILES = {'AdaptiveHybrid': ('ADAPTIVE_HYBRID_ALGORITHM.md', 'AdaptiveHybrid'),
         'VO_TTC': ('VO_TTC_ALGORITHM.md', 'VO/TTC'), 'StopWait': ('STOPWAIT_ALGORITHM.md', 'StopWait'),
         'VFH': ('VFH_PLUS_ALGORITHM.md', 'VFH+'), 'APF': ('APF_ALGORITHM.md', 'APF')}
EPISODES, STEPS = 60, 25


def blocks(name):
    with open(os.path.join(OTHERS, name)) as f:
        return re.findall(r'```python\n(.*?)```', f.read(), re.S)


def block_with(found, text):
    return textwrap.dedent(next(b for b in found if text in b))


def their_code(name):
    """(namespace with their helper functions and grids, the code that computes v_cmd and w_cmd)."""
    file, label = FILES[name]
    found = blocks(file)
    dispatch = next(b for b in found if f'ctrl_name == "{label}"' in b)
    body = textwrap.dedent(dispatch.split('\n', 1)[1])
    helpers = blocks('ADAPTIVE_HYBRID_ALGORITHM.md')     # run_rpp, run_vo, run_mppi, dist_rollout, get_carrot
    ns = {'math': math, 'np': np, 'R_rob': 0.17, 'GOAL_TOL': 0.30, 'a_max': 1.5, 'dt': 0.10}
    exec(block_with(helpers, 'def get_carrot'), ns)
    exec(block_with(helpers, 'def run_rpp'), ns)
    return ns, compile(body, file, 'exec')


def random_world(rng):
    """Random round obstacles as a distance grid, and a route across it."""
    res, x_min, y_min = 0.05, -1.0, -4.0
    px, py = np.meshgrid(np.arange(x_min + res / 2, 9.0, res), np.arange(y_min + res / 2, 4.0, res))
    dist = np.full(px.shape, 10.0)
    for _ in range(rng.integers(0, 12)):
        cx, cy, r = rng.uniform(0, 8), rng.uniform(-3, 3), rng.uniform(0.1, 0.5)
        dist = np.minimum(dist, np.maximum(0.0, np.hypot(px - cx, py - cy) - r))
    xs = np.linspace(0.0, 8.0, int(rng.integers(3, 8)))
    wps = [(float(x), float(rng.uniform(-1.5, 1.5))) for x in xs]
    return Walls(dist, x_min, y_min, res), wps


def random_tracks(rng, x, y):
    return [SimpleNamespace(x=x + rng.uniform(-4, 4), y=y + rng.uniform(-3, 3), vx=rng.uniform(-s, s),
                            vy=rng.uniform(-s, s), r=rng.uniform(0.18, 0.55))
            for s in [rng.choice([0.05, 0.5, 2.0])] for _ in range(rng.choice([0, 0, 1, 2, 3]))]


def compare(name, seed=1):
    """Largest difference in any command, over random episodes; also the modes seen."""
    rng = np.random.default_rng(seed)
    worst, count, modes = 0.0, 0, set()
    for episode in range(EPISODES):
        walls, wps = random_world(rng)
        v_max, w_max = (0.7, 1.82) if episode % 2 else (0.5, 1.5)
        ours = CONTROLLERS[name](walls, v_max, w_max)
        if name == 'AdaptiveHybrid':
            ours.use_mover_radius(R_ROB)     # switch our three changes off: the rest must be the teammate's code
            ours.must_wait, ours.narrow = ours.crosses_ahead, 0.0
        ns, body = their_code(name)
        vfh_ang = np.linspace(-math.pi, math.pi, 72, endpoint=False)
        ns.update(v_max=v_max, w_max=w_max, wps=wps, rng=np.random.default_rng(42), hm='RPP', h_until=0.0,
                  st_ticks=0, vfh_ang=vfh_ang, vfh_cos=np.cos(vfh_ang), vfh_sin=np.sin(vfh_ang),
                  vfh_rs=np.linspace(0.20, 1.60, 8), edt_vec=walls)
        ws = np.linspace(-w_max, w_max, 19)
        for prefix, vs in (('DWB', np.linspace(0.0, v_max, 9)), ('VO', np.linspace(-0.25, v_max, 11))):
            v, w = np.meshgrid(vs, ws)
            ns[prefix + '_V'], ns[prefix + '_W'] = v.ravel(), w.ravel()

        x, y, th = rng.uniform(0, 6), rng.uniform(-2, 2), rng.uniform(-math.pi, math.pi)
        for step in range(STEPS):
            t = step * 0.1
            x, y, th = x + rng.uniform(-0.1, 0.1), y + rng.uniform(-0.1, 0.1), th + rng.uniform(-0.3, 0.3)
            vel = (rng.uniform(-0.1, v_max), rng.uniform(-w_max, w_max))
            tracks = random_tracks(rng, x, y)
            gx, gy = walls.gradient(x, y)
            ns.update(x=x, z=y, th=th, v=vel[0], w=vel[1], t=t, tracks=tracks, d_stat=float(walls(x, y)) - 0.17,
                      gx_s=gx, gz_s=gy, dg=math.hypot(wps[-1][0] - x, wps[-1][1] - y))
            exec(body, ns)
            v, w = ours.step(t, (x, y, th), vel, tracks, wps)
            worst = max(worst, abs(v - ns['v_cmd']), abs(w - ns['w_cmd']))
            count += 1
            if name == 'AdaptiveHybrid':
                modes.add(ours.mode)
                assert ours.mode == ns['hm'], f'mode differs: ours {ours.mode}, theirs {ns["hm"]}'
    return worst, count, modes


def compare_tracker(seed=2):
    """Same lidar points into both trackers; largest difference in any obstacle's state."""
    rng = np.random.default_rng(seed)
    ns = {'math': math, 'np': np}
    exec(block_with(blocks('ADAPTIVE_HYBRID_ALGORITHM.md'), 'class LidarClusterTracker'), ns)
    worst = 0.0
    for _ in range(EPISODES):
        theirs, ours = ns['LidarClusterTracker'](), Tracker()
        movers = [(rng.uniform(1, 5), rng.uniform(-3, 3), rng.uniform(-1, 1), rng.uniform(-1, 1)) for _ in range(3)]
        for step in range(STEPS):
            points = [(x + vx * step * 0.1 + 0.08 * i, y + vy * step * 0.1 + rng.normal(0, 0.02))
                      for x, y, vx, vy in movers if rng.random() > 0.2 for i in range(int(rng.integers(1, 5)))]
            xs, ys = np.array([p[0] for p in points]), np.array([p[1] for p in points])
            a, b = theirs.step(0.0, 0.0, xs, ys, 0.1), ours.step(0.0, 0.0, xs, ys, 0.1)
            assert len(a) == len(b), f'{len(a)} obstacles in theirs, {len(b)} in ours'
            for p, q in zip(a, b):
                worst = max(worst, float(np.max(np.abs(p.s - q.s))), abs(p.r - q.r))
    return worst


def main():
    if not os.path.exists(os.path.join(OTHERS, FILES['VFH'][0])):
        sys.exit(f'nothing to compare with: the teammate\'s files are not in {os.path.abspath(OTHERS)}')
    bad = False
    for name in FILES:
        worst, count, modes = compare(name)
        bad |= worst > 1e-9
        seen = f', modes seen: {", ".join(sorted(modes))}' if modes else ''
        print(f'{name:15} {count} situations, largest difference {worst:.2e}{seen}')
    worst = compare_tracker()
    bad |= worst > 1e-9
    print(f'{"tracker":15} {EPISODES * STEPS} scans, largest difference {worst:.2e}')
    print('DIFFERENT from the teammate\'s code' if bad else 'same as the teammate\'s code')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
