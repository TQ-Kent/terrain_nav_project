import os

import pytest

from terrain_nav_bringup import nav_config

HERE = os.path.dirname(__file__)
CONFIG = os.path.join(HERE, '..', 'config', 'nav.yaml')
PARAMS = os.path.join(HERE, '..', '..', 'terrain_navigation', 'config', 'nav2_params.yaml')


def test_overrides_reach_the_chosen_algorithm():
    cfg = nav_config.merged(CONFIG, 'speed.max_linear=0.8,algorithm.Smac2D.cost_travel_multiplier=4')
    path = nav_config.nav2_params(PARAMS, cfg)
    p = nav_config.load(nav_config.default_algorithms(path, 'Smac2D', 'RPP'))
    controller = p['controller_server']['ros__parameters']
    assert controller['FollowPath']['plugin'].endswith('RegulatedPurePursuitController')
    assert controller['FollowPath']['desired_linear_vel'] == 0.8
    planner = p['planner_server']['ros__parameters']['GridBased']
    assert planner['plugin'].endswith('SmacPlanner2D')
    assert isinstance(planner['cost_travel_multiplier'], float)


@pytest.mark.parametrize('bad', ['nonsense.x=1', 'speed=1'])
def test_unknown_setting_is_refused(bad):
    with pytest.raises(KeyError):
        nav_config.merged(CONFIG, bad)
