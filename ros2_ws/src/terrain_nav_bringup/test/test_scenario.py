import glob
import math
import os

import numpy as np
import pytest
from scipy import ndimage

from terrain_nav_bringup import scenario

FILES = sorted(glob.glob(os.path.join(os.path.dirname(__file__), '..', 'scenarios', '*.json')))
BOX = {'boxes': [{'x': 2.0, 'y': 0.0, 'w': 1.0, 'h': 1.0}], 'circles': [], 'movers': []}


def beam(ranges, degrees):
    return ranges[np.argmin(np.abs(scenario.BEAMS - math.radians(degrees % 360)))]


def test_lidar_measures_from_the_sensor_behind_the_axle():
    r = scenario.raycast(BOX, 0.0, 0.0, 0.0, 0.0)
    assert beam(r, 0) == pytest.approx(1.5 - scenario.LIDAR_X, abs=0.01)
    assert math.isinf(beam(r, 180))
    # turned left by 90 deg, the box is on the robot's right
    assert math.isfinite(beam(scenario.raycast(BOX, 0.0, 0.0, 0.0, math.pi / 2), -90))


def test_clearance_uses_the_rectangle_body():
    assert scenario.clearance(BOX, 0.0, 1.0, 0.0, 0.0) == pytest.approx(0.5 - scenario.FRONT, abs=0.01)
    # facing away, the longer rear reaches further
    assert scenario.clearance(BOX, 0.0, 1.0, 0.0, math.pi) == pytest.approx(0.5 - scenario.REAR, abs=0.01)
    assert scenario.clearance(BOX, 0.0, 1.45, 0.0, 0.0) < 0


def test_mover_goes_there_and_back():
    m = {'r': 0.1, 'x0': 0.0, 'y0': 0.0, 'x1': 2.0, 'y1': 0.0, 'speed': 1.0}
    assert [scenario.mover_position(m, t)[0] for t in (0, 1, 2, 3, 4)] == pytest.approx([0, 1, 2, 1, 0])


@pytest.mark.parametrize('path', FILES, ids=os.path.basename)
def test_goal_is_reachable(path):
    s = scenario.load(path)
    dist, ox, oy = scenario.grid(s)
    labels, _ = ndimage.label(dist > 0.25)       # a little over Nav2's robot_radius of 0.22

    def cell(x, y):
        return labels[int((y - oy) / 0.05), int((x - ox) / 0.05)]
    assert cell(0, 0) != 0 and cell(0, 0) == cell(s['goal']['x'], s['goal']['y'])
    assert scenario.clearance(s, 0.0, 0.0, 0.0, 0.0) > 0.1


def test_scenarios_are_found():
    assert FILES


def test_unmapped_obstacle_is_seen_but_not_in_the_map():
    s = {'bounds': {'x_min': 0.0, 'x_max': 3.0, 'y_min': -1.0, 'y_max': 1.0},
         'boxes': [], 'circles': [], 'movers': [], 'unmapped': [{'x': 2.0, 'y': 0.0, 'r': 0.1}]}
    assert beam(scenario.raycast(s, 0.0, 0.0, 0.0, 0.0), 0) == pytest.approx(1.9 - scenario.LIDAR_X, abs=0.01)
    assert scenario.grid(s)[0].min() > 0.5


def test_t0_starts_a_mover_further_along_its_track():
    mover = {'x0': 0.0, 'y0': 0.0, 'x1': 4.0, 'y1': 0.0, 'speed': 1.0}
    assert scenario.mover_position(dict(mover, t0=1.0), 0.0) == scenario.mover_position(mover, 1.0)


def test_looped_finds_a_circle_but_not_a_straight_or_a_detour():
    angle = [i * 0.1 for i in range(80)]
    circle = [(math.cos(a), math.sin(a)) for a in angle]               # 1 m radius, goes round once
    straight = [(0.05 * i, 0.0) for i in range(200)]
    detour = [(0.05 * i, 0.0) for i in range(60)] + [(3.0, 0.05 * i) for i in range(60)]
    assert scenario.looped(circle)
    assert not scenario.looped(straight)
    assert not scenario.looped(detour)


def corridor(mover):
    """A corridor 1.8 m wide from the start to the goal with one mover in it."""
    return {'bounds': {'x_min': -1.0, 'x_max': 5.0, 'y_min': -2.0, 'y_max': 2.0}, 'goal': {'x': 4.0, 'y': 0.0},
            'boxes': [{'x': 2.0, 'y': 1.0, 'w': 8.0, 'h': 0.2}, {'x': 2.0, 'y': -1.0, 'w': 8.0, 'h': 0.2}],
            'circles': [], 'unmapped': [], 'movers': [dict(x0=2.0, x1=2.0, **mover)]}


def test_a_mover_crossing_the_corridor_can_be_passed_by_waiting():
    assert scenario.solvable(corridor(dict(r=0.2, y0=-0.7, y1=0.7, speed=0.15)))


def test_a_mover_filling_the_corridor_cannot_be_passed():
    assert not scenario.solvable(corridor(dict(r=0.7, y0=0.0, y1=0.0, speed=0.0)))


def test_shortest_route_reaches_the_goal():
    length, route = scenario.shortest_route(corridor(dict(r=0.2, y0=0.0, y1=0.0, speed=0.0)))
    assert 3.9 < length < 4.2 and math.hypot(route[-1][0] - 4.0, route[-1][1]) < 0.1


def test_dense_demo_map_can_be_crossed_and_its_movers_clear_the_posts():
    s = scenario.load(os.path.join(os.path.dirname(__file__), '..', 'scenarios', 'demo_dense.json'))
    for m in s['movers']:
        for t in range(0, 60):
            x, y = scenario.mover_position(m, t)
            assert scenario.distance_to_obstacles(dict(s, movers=[]), 0.0, x, y) > m['r']
    assert len(s['circles']) == 20 and len(s['movers']) == 7 and scenario.solvable(s)


@pytest.mark.parametrize('name', ['demo_6', 'demo_10'])
def test_demo_map_has_no_clear_edge_and_can_be_crossed(name):
    s = scenario.load(os.path.join(os.path.dirname(__file__), '..', 'scenarios', name + '.json'))
    b, movers = s['bounds'], s['movers']
    assert not s['circles'] and len(s['boxes']) == 4          # outer wall only
    ys = [m[k] for m in movers for k in ('y0', 'y1')]
    xs = [m[k] for m in movers for k in ('x0', 'x1')]
    r = movers[0]['r']
    # a mover sweeps within 0.3 m of the top, bottom and far wall faces (walls are 0.2 m thick)
    assert max(ys) + r > b['y_max'] - 0.2 - 0.3 and min(ys) - r < b['y_min'] + 0.2 + 0.3
    assert max(xs) + r > b['x_max'] - 0.2 - 0.3
    # rails running the same way are less than 2.5 m apart, so there is no wide lane to hide in
    for rails in (sorted(m['x0'] for m in movers if m['x0'] == m['x1']), sorted(m['y0'] for m in movers if m['y0'] == m['y1'])):
        assert all(b2 - a < 2.5 for a, b2 in zip(rails, rails[1:]))
    assert scenario.solvable(s)
