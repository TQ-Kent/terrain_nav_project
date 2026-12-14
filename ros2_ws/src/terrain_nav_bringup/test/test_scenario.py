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
