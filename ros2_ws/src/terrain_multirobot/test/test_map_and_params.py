import os
import sys

import yaml

HERE = os.path.dirname(__file__)
SRC = os.path.abspath(os.path.join(HERE, '..', '..'))
PARAMS = os.path.join(SRC, 'terrain_navigation', 'config', 'nav2_params_maze.yaml')
PKG = os.path.join(SRC, 'terrain_multirobot')


def test_start_and_tasks_have_room_on_the_map():
    with open(os.path.join(PKG, 'maps', 'plant_yard.yaml')) as f:
        info = yaml.safe_load(f)
    with open(os.path.join(PKG, 'maps', info['image']), 'rb') as f:
        _, size, _, pixels = f.read().split(b'\n', 3)
    width, height = map(int, size.split())
    with open(os.path.join(PKG, 'config', 'tasks_plant.yaml')) as f:
        points = [(t['x'], t['y']) for t in yaml.safe_load(f)['tasks']]
    res, (ox, oy, _) = info['resolution'], info['origin']
    for x, y in points + [(0.0, 0.0), (0.0, 0.9), (0.0, -0.9)]:
        col, row = int((x - ox) / res), height - 1 - int((y - oy) / res)
        for dc in range(-5, 6):        # 0.25 m around the point
            for dr in range(-5, 6):
                assert pixels[(row + dr) * width + col + dc] == 254, (x, y)


def test_namespace_params():
    sys.path.insert(0, os.path.join(SRC, 'terrain_nav_bringup'))
    from terrain_nav_bringup.maze_config import namespace_params
    out = namespace_params(PARAMS, 'robot2', tag='_test')
    p = yaml.safe_load(open(out))
    os.remove(out)
    assert p['bt_navigator']['ros__parameters']['robot_base_frame'] == 'robot2/base_link'
    assert p['collision_monitor']['ros__parameters']['base_frame_id'] == 'robot2/base_footprint'
    local = p['local_costmap']['local_costmap']['ros__parameters']
    assert local['robot_base_frame'] == 'robot2/base_link' and local['global_frame'] == 'odom'
    assert local['obstacle_layer']['scan']['topic'] == 'scan'
    assert local['obstacle_layer']['observation_sources'] == 'scan peers'
    assert p['collision_monitor']['ros__parameters']['observation_sources'] == ['scan', 'peers']
    assert p['global_costmap']['global_costmap']['ros__parameters']['static_layer']['map_topic'] == '/map'
