import numpy as np

from team_controllers.common import Walls
from team_controllers.node import CONTROLLERS, pose_at
from team_controllers.tracker import Tracker, TrackedObs
from terrain_nav_bringup import nav_config

ROUTE = [(0.0, 0.0), (10.0, 0.0)]
OPEN_FLOOR = Walls(np.full((200, 400), 10.0), -5.0, -5.0)


def moving(x, y, vx, vy):
    track = TrackedObs(x, y, 0.3)
    track.s = np.array([x, y, vx, vy])
    track.age = 5
    return track


def run(name, tracks):
    controller = CONTROLLERS[name](OPEN_FLOOR, 0.5, 1.5)
    return controller, controller.step(0.0, (0.0, 0.0, 0.0), (0.3, 0.0), tracks, ROUTE)


def test_launch_knows_every_controller():
    assert set(CONTROLLERS) == set(nav_config.TEAM_CONTROLLERS)


def test_every_controller_drives_along_an_empty_route():
    for name in CONTROLLERS:
        _, (v, w) = run(name, [])
        assert v > 0.3 and abs(w) < 0.3, name


def test_hybrid_stops_for_a_slow_crosser_and_dodges_a_fast_one():
    hybrid, command = run('AdaptiveHybrid', [moving(2.0, 1.0, 0.0, -0.3)])
    assert hybrid.mode == 'WAIT' and command == (0.0, 0.0)
    assert run('AdaptiveHybrid', [moving(3.0, 1.0, 0.0, -2.0)])[0].mode == 'VO'


def test_stop_wait_stops_for_something_just_ahead():
    assert run('StopWait', [moving(1.5, 0.0, 0.0, 0.0)])[1] == (0.0, 0.0)


def test_tracker_learns_the_speed_of_a_moving_obstacle():
    tracker = Tracker()
    for i in range(20):
        y = 1.0 - 0.05 * i                        # 0.5 m/s at 10 scans a second
        tracks = tracker.step(0.0, 0.0, np.array([3.0, 3.0, 3.0]), np.array([y - 0.1, y, y + 0.1]), 0.1)
    assert len(tracks) == 1 and abs(tracks[0].vy + 0.5) < 0.1


def test_hybrid_uses_the_whole_body_against_movers_but_not_against_walls():
    hybrid = CONTROLLERS['AdaptiveHybrid'](Walls(np.full((200, 400), 1.0), -5.0, -5.0), 0.5, 1.5)
    crosser = [moving(0.6, 0.0, 0.0, 0.5)]
    for part in (hybrid, hybrid.rpp, hybrid.vo, hybrid.mppi):
        assert abs(part.gap(0.0, 0.0, [], 0.0) - (1.0 - 0.17)) < 1e-9
        assert abs(part.gap(0.0, 0.0, crosser, 0.0) - (0.6 - crosser[0].r - 0.25)) < 1e-9


def test_hybrid_waits_only_for_a_mover_it_would_meet():
    assert run('AdaptiveHybrid', [moving(1.2, -0.5, 0.0, 0.2)])[0].mode == 'WAIT'     # enters the lane as the robot arrives
    assert run('AdaptiveHybrid', [moving(2.0, 0.8, 0.0, 0.2)])[0].mode == 'RPP'       # has passed and moves away


def test_hybrid_lets_vo_drive_close_to_a_wall():
    hybrid = CONTROLLERS['AdaptiveHybrid'](Walls(np.full((200, 400), 0.4), -5.0, -5.0), 0.5, 1.5)
    hybrid.step(0.0, (0.0, 0.0, 0.0), (0.0, 0.0), [], [(0.0, 0.0), (5.0, 0.0)])
    assert hybrid.trigger == 'narrow place'


def test_pose_at_scan_time_includes_the_motion_since_the_last_odom():
    odom = [(1.0, 0.0, 0.0, 0.0, 0.5, 1.0), (1.05, 0.025, 0.0, 0.05, 0.5, 1.0)]     # 0.5 m/s, turning 1 rad/s
    x, _, yaw = pose_at(odom, 1.10)
    assert abs(x - 0.05) < 1e-3 and abs(yaw - 0.10) < 1e-9
