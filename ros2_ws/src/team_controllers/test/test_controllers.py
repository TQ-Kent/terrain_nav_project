import os

import numpy as np

from team_controllers.common import Walls
from team_controllers.node import CONTROLLERS, pose_at
from team_controllers.tracker import Tracker, TrackedObs
from terrain_nav_bringup import nav_config, scenario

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
        controller, _ = run(name, [])
        for _ in range(10):      # Swerve speeds up gradually
            v, w = controller.step(0.0, (0.0, 0.0, 0.0), (0.3, 0.0), [], ROUTE)
        assert v > 0.3 and abs(w) < 0.3, name


def test_hybrid_stops_for_a_slow_crosser_and_dodges_a_fast_one():
    hybrid, command = run('AdaptiveHybrid', [moving(2.0, 1.0, 0.0, -0.3)])
    assert hybrid.mode == 'WAIT' and command == (0.0, 0.0)
    assert run('AdaptiveHybrid', [moving(3.0, 1.0, 0.0, -2.0)])[0].mode == 'VO'


def test_swerve_goes_around_a_mover_without_stopping():
    swerve, pose, mover = CONTROLLERS['Swerve'](OPEN_FLOOR, 0.5, 1.5), np.zeros(3), moving(4.0, 0.0, -0.3, 0.0)
    nearest, slowest, widest = 9.0, 9.0, 0.0
    for i in range(170):                                  # 17 s; the mover comes straight at the robot
        v, w = swerve.step(i * 0.1, pose, (0.0, 0.0), [mover], ROUTE)
        pose += (v * np.cos(pose[2]) * 0.1, v * np.sin(pose[2]) * 0.1, w * 0.1)
        mover.s[0] -= 0.03
        nearest = min(nearest, np.hypot(pose[0] - mover.x, pose[1]) - mover.r)
        slowest, widest = min(slowest, v) if i > 10 else 9.0, max(widest, abs(pose[1]))
    assert nearest > 0.25 and slowest > 0.25              # keeps clear of the body and keeps driving
    assert widest > 0.4 and pose[0] > 7.0


def test_swerve_does_not_change_sides_when_the_plan_does():
    swerve, pose, mover = CONTROLLERS['Swerve'](OPEN_FLOOR, 0.5, 1.5), np.zeros(3), moving(3.5, 0.0, -0.5, 0.0)
    swerve.v = 0.5
    nearest, slowest = 9.0, 9.0
    for i in range(60):                                   # 6 s; from 0.6 s on Nav2 plans around the mover, changing sides
        side = 0.0 if i < 6 else (1.0, -1.0)[(i - 6) // 10 % 2]
        route = [(pose[0], pose[1]), (max(mover.x, pose[0] + 0.3), side), (10.0, 0.0)]
        v, w = swerve.step(i * 0.1, pose, (0.0, 0.0), [mover], route)
        pose += (v * np.cos(pose[2]) * 0.1, v * np.sin(pose[2]) * 0.1, w * 0.1)
        mover.s[0] -= 0.05
        nearest, slowest = min(nearest, np.hypot(pose[0] - mover.x, pose[1]) - mover.r), min(slowest, v)
    assert nearest > 0.25 and slowest > 0.25


def test_swerve_steps_aside_for_a_mover_that_comes_over_the_goal():
    swerve, pose, mover = CONTROLLERS['Swerve'](OPEN_FLOOR, 0.5, 1.5), np.array([9.0, 0.0, 0.0]), moving(11.0, 0.0, -0.4, 0.0)
    nearest = 9.0
    for i in range(90):
        v, w = swerve.step(i * 0.1, pose, (0.0, 0.0), [mover], ROUTE)      # the goal is at x = 10
        pose += (v * np.cos(pose[2]) * 0.1, v * np.sin(pose[2]) * 0.1, w * 0.1)
        mover.s[0] -= 0.04
        nearest = min(nearest, np.hypot(pose[0] - mover.x, pose[1]) - mover.r)
    assert nearest > 0.25


def test_swerve_does_not_stand_in_front_of_a_doorway_for_ever():
    course = scenario.load(os.path.join(os.path.dirname(scenario.__file__), '..', 'scenarios', 'course.json'))
    walls = Walls.from_world(course)
    swerve, pose = CONTROLLERS['Swerve'](walls, 0.5, 1.5), np.array([3.76, -1.72, 0.88])   # it stood here in Unity
    route = [(3.76, -1.72), (4.0, -1.35), (4.4, -1.0), (5.0, -1.2), (5.6, -1.5), (6.5, -1.4), (7.8, 0.15)]
    for i in range(200):
        v, w = swerve.step(i * 0.1, pose, (0.0, 0.0), [], route)
        pose += (v * np.cos(pose[2]) * 0.1, v * np.sin(pose[2]) * 0.1, w * 0.1)
        assert walls(pose[0], pose[1]) > 0.17
    assert pose[0] > 4.8


def test_adaptive_swerve_dodges_where_the_hybrid_waits():
    crosser = [moving(1.5, -1.2, 0.0, 0.3)]
    assert run('AdaptiveHybrid', crosser)[0].mode == 'WAIT'
    assert run('AdaptiveSwerve', crosser)[0].mode == 'VO'
    assert run('AdaptiveSwerve', [])[0].mode == 'RPP'


def test_swerve_starts_from_the_robots_speed_after_another_mode_drove():
    swerve = CONTROLLERS['Swerve'](OPEN_FLOOR, 0.5, 1.5)
    swerve.step(0.0, (0.0, 0.0, 0.0), (0.0, 0.0), [], ROUTE)
    v, _ = swerve.step(5.0, (1.0, 0.0, 0.0), (0.5, 0.0), [], ROUTE)
    assert v > 0.4


def test_stop_wait_stops_for_something_just_ahead():
    assert run('StopWait', [moving(1.5, 0.0, 0.0, 0.0)])[1] == (0.0, 0.0)


def test_tracker_learns_the_speed_of_a_moving_obstacle():
    tracker = Tracker()
    for i in range(20):
        y = 1.0 - 0.05 * i                        # 0.5 m/s at 10 scans a second
        tracks = tracker.step(0.0, 0.0, np.array([3.0, 3.0, 3.0]), np.array([y - 0.1, y, y + 0.1]), 0.1)
    assert len(tracks) == 1 and abs(tracks[0].vy + 0.5) < 0.1


def test_tracker_tells_two_touching_movers_apart():
    angle = np.linspace(-0.25, 0.25, 40)
    dx, dy = np.cos(angle), np.sin(angle)
    ranges = np.full(len(angle), np.inf)
    for cx, cy in ((3.0, -0.28), (3.0, 0.28)):            # circles of 0.3 m, as the lidar at (0, 0) sees them
        along = cx * dx + cy * dy
        room = 0.3 ** 2 - (cx ** 2 + cy ** 2 - along ** 2)
        ranges = np.where(room > 0, np.minimum(ranges, along - np.sqrt(np.maximum(room, 0))), ranges)
    seen = np.isfinite(ranges)
    xs, ys = ranges[seen] * dx[seen], ranges[seen] * dy[seen]
    assert len(Tracker().step(0.0, 0.0, xs, ys, 0.1)) == 1                  # the teammate's tracker, used by the others
    assert len(Tracker(split=True).step(0.0, 0.0, xs, ys, 0.1)) == 2
    one = ys > 0.05
    assert len(Tracker(split=True).step(0.0, 0.0, xs[one], ys[one], 0.1)) == 1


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
