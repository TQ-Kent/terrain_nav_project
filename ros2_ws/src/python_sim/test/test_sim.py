from python_sim.sim import world_markers


def test_markers_show_every_obstacle_and_the_goal():
    world = {'goal': {'x': 7, 'y': 0}, 'boxes': [{'x': 1, 'y': 0, 'w': 0.2, 'h': 1}], 'circles': [],
             'unmapped': [{'x': 2, 'y': 0, 'r': 0.1}],
             'movers': [{'r': 0.2, 'x0': 4, 'y0': -1, 'x1': 4, 'y1': 1, 'speed': 1.0}]}
    markers = world_markers(world, 1.0).markers
    assert [(m.pose.position.x, m.pose.position.y) for m in markers[:-1]] == [(1, 0), (2, 0), (4, 0), (7, 0)]
    assert markers[-1].header.frame_id == 'base_scan' and len(markers[-1].points) == 97   # the lidar range ring
