from terrain_nav_bringup.auto_goal import goal_for


def test_goal_comes_from_the_map_file():
    goal = goal_for({'goal': {'x': 7, 'y': -1}})
    assert goal.pose.header.frame_id == 'map'
    assert (goal.pose.pose.position.x, goal.pose.pose.position.y) == (7.0, -1.0)


def test_random_goal_is_free_and_far_from_the_last_one():
    import numpy as np
    from terrain_nav_bringup.auto_goal import random_goal
    world = {'bounds': {'x_min': -1.0, 'x_max': 5.0, 'y_min': -2.0, 'y_max': 2.0}, 'boxes': [], 'circles': [], 'movers': [],
             'goal': {'x': 0.0, 'y': 0.0}}
    rng = np.random.default_rng(1)
    for _ in range(20):
        g = random_goal(world, {'x': 0.0, 'y': 0.0}, rng)
        assert (g['x'] ** 2 + g['y'] ** 2) ** 0.5 >= 1.5 and -1.0 < g['x'] < 5.0 and -2.0 < g['y'] < 2.0
