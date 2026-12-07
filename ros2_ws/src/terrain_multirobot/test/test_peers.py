import math

from terrain_multirobot.peers import CENTRE_X, RADIUS, peer_points


def test_outline_follows_heading_with_no_gap_wider_than_a_cell():
    pts = peer_points([(1.0, 2.0, math.pi / 2)])
    assert all(abs(math.hypot(x - 1.0, y - (2.0 + CENTRE_X)) - RADIUS) < 1e-9 for x, y in pts)
    assert max(math.dist(a, b) for a, b in zip(pts, pts[1:] + pts[:1])) <= 0.05
    assert peer_points([]) == []
