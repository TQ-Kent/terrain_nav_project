from terrain_nav_bringup.auto_goal import goal_for


def test_goal_comes_from_the_map_file():
    goal = goal_for({'goal': {'x': 7, 'y': -1}})
    assert goal.pose.header.frame_id == 'map'
    assert (goal.pose.pose.position.x, goal.pose.pose.position.y) == (7.0, -1.0)
