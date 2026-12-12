from terrain_nav_bringup.adaptive import HIGH, LOW, radius_for


def test_margin_follows_free_space_within_limits():
    assert radius_for([5.0] * 360, 0.12, 10.0) == HIGH
    assert radius_for([0.2] * 360, 0.12, 10.0) == LOW
    assert radius_for([0.8] * 360, 0.12, 10.0) == 0.5


def test_stray_ray_and_empty_scan():
    assert radius_for([0.13] + [5.0] * 359, 0.12, 10.0) == HIGH
    assert radius_for([float('inf'), 0.0], 0.12, 10.0) is None
