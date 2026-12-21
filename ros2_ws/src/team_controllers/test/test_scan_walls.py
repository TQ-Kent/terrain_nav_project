import math

import numpy as np

from team_controllers.scan_walls import ScanWalls
from terrain_nav_bringup import scenario

WORLD = {'boxes': [{'x': 3.0, 'y': 0.0, 'w': 0.2, 'h': 6.0}], 'circles': [], 'unmapped': [],
         'movers': [{'r': 0.2, 'x0': 1.5, 'y0': -1.5, 'x1': 1.5, 'y1': 1.5, 'speed': 0.0}]}


def scan_points(world, t, x):
    """What the lidar of a robot at (x, 0) facing +x sees, as points in beam order."""
    r = scenario.raycast(world, t, x, 0.0, 0.0)
    ok = np.isfinite(r)
    a = scenario.BEAMS[ok]
    return x + scenario.LIDAR_X + r[ok] * np.cos(a), r[ok] * np.sin(a)


def labels(speed, seconds=4.0):
    walls = ScanWalls()
    mover = dict(WORLD['movers'][0], speed=speed, t0=10.0 if speed else 0.0)   # a moving one starts mid-track
    if not speed:
        mover.update(y0=0.0, y1=0.0)
    world = dict(WORLD, movers=[mover])
    for i in range(int(seconds * 10)):
        t = i * 0.1
        xs, ys = scan_points(world, t, 0.0)
        moving = walls.update(t, xs, ys)
    return xs, ys, moving, walls


def test_wall_is_fixed_and_circle_moves_at_slow_and_fast_speed():
    for speed in (0.15, 0.5):
        xs, ys, moving, _ = labels(speed)
        on_wall = xs > 2.5
        # wall that was hidden behind the circle a moment ago looks new, and so counts as moving for a second or so
        assert moving[on_wall].mean() < 0.35, speed
        assert moving[~on_wall].mean() > 0.8, speed


def test_standing_circle_is_fixed_and_the_distance_field_sees_it():
    xs, ys, moving, walls = labels(0.0)
    assert not moving.any()
    assert abs(float(walls(1.3, 0.0)) - 0.0) < 0.15      # the circle's surface at x = 1.3
    assert float(walls(2.0, 0.0)) > 0.5                  # open floor between the circle and the wall
    gx, gy = walls.gradient(2.0, 0.0)
    assert math.isfinite(gx) and math.isfinite(gy)


def test_nothing_fixed_means_open_floor():
    walls = ScanWalls()
    assert float(walls(1.0, 1.0)) == 10.0
