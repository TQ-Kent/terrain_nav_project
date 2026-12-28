import math

import numpy as np

from team_controllers.scan_walls import ScanWalls
from team_controllers.tracker import Tracker
from terrain_nav_bringup import scenario

WORLD = {'boxes': [{'x': 3.0, 'y': 0.0, 'w': 0.2, 'h': 6.0}], 'circles': [], 'unmapped': [],
         'movers': [{'r': 0.2, 'x0': 1.5, 'y0': -1.5, 'x1': 1.5, 'y1': 1.5, 'speed': 0.0}]}


def scan_points(world, t, x):
    """What the lidar of a robot at (x, 0) facing +x sees: points in beam order, its pose and all ranges."""
    r = scenario.raycast(world, t, x, 0.0, 0.0)
    ok = np.isfinite(r)
    a = scenario.BEAMS[ok]
    lidar_x = x + scenario.LIDAR_X
    return lidar_x + r[ok] * np.cos(a), r[ok] * np.sin(a), (lidar_x, 0.0, 0.0), np.where(ok, r, scenario.RANGE_MAX)


def labels(speed, seconds=4.0):
    walls = ScanWalls()
    mover = dict(WORLD['movers'][0], speed=speed, t0=10.0 if speed else 0.0)   # a moving one starts mid-track
    if not speed:
        mover.update(y0=0.0, y1=0.0)
    world = dict(WORLD, movers=[mover])
    for i in range(int(seconds * 10)):
        t = i * 0.1
        xs, ys, lidar, ranges = scan_points(world, t, 0.0)
        moving = walls.update(t, xs, ys, lidar, ranges)
    return xs, ys, moving, walls


def test_wall_is_fixed_and_circle_moves_at_slow_and_fast_speed():
    for speed in (0.15, 0.5):
        xs, ys, moving, _ = labels(speed)
        on_wall = xs > 2.5
        assert not moving[on_wall].any(), speed      # also where the circle hid the wall a moment ago
        assert moving[~on_wall].mean() > 0.8, speed


def test_standing_circle_is_fixed_and_the_distance_field_sees_it():
    xs, ys, moving, walls = labels(0.0)
    assert not moving.any()
    assert abs(float(walls(1.3, 0.0)) - 0.0) < 0.15      # the circle's surface at x = 1.3
    assert float(walls(2.0, 0.0)) > 0.5                  # open floor between the circle and the wall
    gx, gy = walls.gradient(2.0, 0.0)
    assert math.isfinite(gx) and math.isfinite(gy)


def follow(mover, seconds):
    """Lidar, ScanWalls and Tracker together, as in the node; the robot stands still."""
    walls, tracker = ScanWalls(), Tracker()
    for i in range(int(seconds * 10)):
        xs, ys, lidar, ranges = scan_points(dict(WORLD, movers=[mover]), i * 0.1, 0.0)
        moving = walls.update(i * 0.1, xs, ys, lidar, ranges, tracker.tracks)
        tracker.step(lidar[0], lidar[1], xs[moving], ys[moving], 0.1)
    return xs, moving, tracker.tracks


def test_mover_that_turns_and_drives_away_stays_a_mover():
    # comes from x = 2.5 to x = 1.0 in 3.75 s, then drives straight away again
    _, _, tracks = follow({'r': 0.2, 'x0': 2.5, 'y0': 0.0, 'x1': 1.0, 'y1': 0.0, 'speed': 0.4}, 5.5)
    assert len(tracks) == 1 and tracks[0].vx > 0.2


def test_mover_beside_a_wall_is_a_mover_and_the_wall_is_not():
    # its surface passes 0.1 m from the wall, whose face is at x = 2.9
    xs, moving, tracks = follow({'r': 0.2, 'x0': 2.6, 'y0': -1.5, 'x1': 2.6, 'y1': 1.5, 'speed': 0.4}, 4.5)
    assert len(tracks) == 1 and tracks[0].vy > 0.2
    assert not moving[xs > 2.88].any()


def test_nothing_fixed_means_open_floor():
    walls = ScanWalls()
    assert float(walls(1.0, 1.0)) == 10.0
