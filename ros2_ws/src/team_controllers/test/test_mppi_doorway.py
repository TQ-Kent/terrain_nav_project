import math

from team_controllers.common import Walls
from team_controllers.mppi import Mppi
from terrain_nav_bringup import scenario

# a wall across the route with a 0.80 m doorway at x = 2.4, goal 5 m ahead
WORLD = {'bounds': {'x_min': -1.2, 'x_max': 6.0, 'y_min': -2.5, 'y_max': 2.5}, 'goal': {'x': 5.0, 'y': 0.0},
         'boxes': [{'x': 2.4, 'y': -1.25, 'w': 0.2, 'h': 1.7}, {'x': 2.4, 'y': 1.25, 'w': 0.2, 'h': 1.7}],
         'circles': [], 'movers': []}


def test_mppi_alone_drives_through_a_doorway_without_touching():
    mppi = Mppi(Walls.from_world(WORLD), 0.5, 1.5)
    x, y, th, v, w, t, closest = 0.0, 0.3, 0.0, 0.0, 0.0, 0.0, 9.0
    route = [(0.0, 0.3), (5.0, 0.0)]
    while t < 20 and math.hypot(5.0 - x, y) > 0.3:
        v, w = mppi.step(t, (x, y, th), (v, w), [], route)
        th += w * 0.1
        x, y, t = x + v * math.cos(th) * 0.1, y + v * math.sin(th) * 0.1, t + 0.1
        closest = min(closest, scenario.clearance(WORLD, 0.0, x, y, th))
    assert t < 20 and closest > 0.05
