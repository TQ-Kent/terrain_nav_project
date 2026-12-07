#!/usr/bin/env python3
"""Record and analyse a multi-robot run (what slows or stops each robot).

    export ROS_DOMAIN_ID=44 ROS_LOCALHOST_ONLY=0 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
    python3 tools/multi_record.py record /tmp/run 3 [seconds]      # while bringup_multirobot is running
    python3 tools/multi_record.py analyze /tmp/run

Samples at 5 Hz per robot: pose (TF map -> robotK/base_link), the three stages of the velocity chain
(controller /cmd_vel_nav, smoother /cmd_vel_smoothed, final /cmd_vel after the Collision Monitor), the
Collision Monitor state (which polygon, which action), the nearest lidar return, the nearest other robot,
and the simulation clock rate against wall time.
"""
import csv
import json
import math
import subprocess
import sys
import time

ACTIONS = ['compute_path_to_pose', 'follow_path', 'spin', 'backup', 'wait', 'navigate_to_pose']


COLUMNS = ['wall', 'sim', 'robot', 'x', 'y', 'yaw', 'v_nav', 'w_nav', 'v_smooth', 'v_final', 'w_final',
           'monitor', 'nearest_lidar', 'nearest_robot']


def record(prefix, n, seconds):
    import rclpy
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import Twist
    from nav2_msgs.msg import CollisionMonitorState
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node('multi_record')
    buf = Buffer()
    TransformListener(buf, node)
    state = {k: dict(v_nav=0.0, w_nav=0.0, v_smooth=0.0, v_final=0.0, w_final=0.0, monitor='', lidar=float('nan'))
             for k in range(n)}
    clock = {'sim': 0.0}
    node.create_subscription(Clock, '/clock', lambda m: clock.__setitem__('sim', m.clock.sec + m.clock.nanosec * 1e-9), 10)

    def twist(k, field_v, field_w):
        def cb(m):
            state[k][field_v] = m.linear.x
            if field_w:
                state[k][field_w] = m.angular.z
        return cb

    def scan(k):
        def cb(m):
            r = [x for x in m.ranges if m.range_min < x < m.range_max and math.isfinite(x)]
            state[k]['lidar'] = min(r) if r else float('nan')
        return cb

    def mon(k):
        def cb(m):
            state[k]['monitor'] = f'{m.polygon_name}:{m.action_type}'
        return cb

    for k in range(n):
        node.create_subscription(Twist, f'/robot{k}/cmd_vel_nav', twist(k, 'v_nav', 'w_nav'), 10)
        node.create_subscription(Twist, f'/robot{k}/cmd_vel_smoothed', twist(k, 'v_smooth', None), 10)
        node.create_subscription(Twist, f'/robot{k}/cmd_vel', twist(k, 'v_final', 'w_final'), 10)
        node.create_subscription(LaserScan, f'/robot{k}/scan', scan(k), qos_profile_sensor_data)
        node.create_subscription(CollisionMonitorState, f'/robot{k}/collision_monitor_state', mon(k), 10)

    goals = {}   # (robot, action, goal id) -> [first seen, ended, final status]

    def status(k, action):
        def cb(m):
            for g in m.status_list:
                e = goals.setdefault((k, action, bytes(g.goal_info.goal_id.uuid).hex()), [time.time(), None, 0])
                if g.status >= 4 and e[1] is None:      # 4 succeeded, 5 canceled, 6 aborted
                    e[1], e[2] = time.time(), g.status
        return cb

    for k in range(n):
        for a in ACTIONS:
            node.create_subscription(GoalStatusArray, f'/robot{k}/{a}/_action/status', status(k, a), 10)

    cpu, odom_publishers = [], 0
    rows = []
    t_end = time.time() + seconds
    next_sample = time.time()
    next_cpu = time.time() + 60
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.time() < next_sample:
            continue
        next_sample += 0.2
        if time.time() > next_cpu:
            next_cpu += 30
            out = subprocess.run(['ps', '-eo', 'pcpu=,comm='], capture_output=True, text=True).stdout
            cpu.append([line.split(None, 1) for line in out.splitlines()])
            odom_publishers = max(odom_publishers, sum(node.count_publishers(t) for t in
                                                       ['/odom'] + [f'/robot{k}/odom' for k in range(n)]))
        poses = {}
        for k in range(n):
            try:
                t = buf.lookup_transform('map', f'robot{k}/base_link', rclpy.time.Time())
                q = t.transform.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                poses[k] = (t.transform.translation.x, t.transform.translation.y, yaw)
            except Exception:
                pass
        for k, (x, y, yaw) in poses.items():
            others = [math.hypot(x - ox, y - oy) for j, (ox, oy, _) in poses.items() if j != k]
            s = state[k]
            rows.append([round(time.time(), 2), round(clock['sim'], 2), k, round(x, 3), round(y, 3), round(yaw, 3),
                         round(s['v_nav'], 3), round(s['w_nav'], 3), round(s['v_smooth'], 3), round(s['v_final'], 3),
                         round(s['w_final'], 3), s['monitor'], round(s['lidar'], 3),
                         round(min(others), 3) if others else ''])
    with open(prefix + '_samples.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(COLUMNS)
        w.writerows(rows)
    with open(prefix + '_events.json', 'w') as f:
        json.dump({'goals': [[k, a, *v] for (k, a, _), v in goals.items()], 'cpu': cpu,
                   'odom_publishers': odom_publishers}, f)
    print(f'{len(rows)} samples -> {prefix}_samples.csv')


def analyze_events(prefix):
    with open(prefix + '_events.json') as f:
        ev = json.load(f)
    print(f"\nodom publishers seen: {ev['odom_publishers']}")
    print('action                  count  ok  aborted  total_s  median_s  max_s')
    for a in ACTIONS:
        g = [e for e in ev['goals'] if e[1] == a]
        d = sorted(e[3] - e[2] for e in g if e[3] is not None)
        if g:
            print(f'{a:22s} {len(g):6d} {sum(e[4] == 4 for e in g):3d} {sum(e[4] == 6 for e in g):8d} '
                  f'{sum(d):8.1f} {d[len(d) // 2] if d else 0:9.3f} {d[-1] if d else 0:6.1f}')
    totals = {}
    for snap in ev['cpu']:
        for pcpu, comm in snap:
            totals[comm] = totals.get(comm, 0.0) + float(pcpu) / len(ev['cpu'])
    print('CPU % by process name (100 = one core):',
          ', '.join(f'{c} {v:.0f}' for c, v in sorted(totals.items(), key=lambda x: -x[1])[:10]))


def analyze(prefix):
    rows = list(csv.DictReader(open(prefix + '_samples.csv')))
    if not rows:
        print('no samples')
        return
    # the recorder can outlive the run: samples after the sim clock stops would skew every ratio
    last = max(float(r['sim']) for r in rows)
    rows = rows[:next(i for i, r in enumerate(rows) if float(r['sim']) == last) + 1]
    wall0, wall1 = float(rows[0]['wall']), float(rows[-1]['wall'])
    sim0, sim1 = float(rows[0]['sim']), float(rows[-1]['sim'])
    print(f'wall {wall1 - wall0:.0f} s, sim {sim1 - sim0:.0f} s -> simulation speed {(sim1 - sim0) / max(wall1 - wall0, 1e-9):.2f}x real time')
    for k in sorted({int(r['robot']) for r in rows}):
        rs = [r for r in rows if int(r['robot']) == k]
        dt_sim = 0.2 * (sim1 - sim0) / max(wall1 - wall0, 1e-9)    # sim seconds per sample
        cats = {'moving': 0, 'cmd_zero_at_controller': 0, 'smoother_zero': 0, 'monitor_zero': 0, 'chain_ok_not_moving': 0}
        slow_reason = {}
        dist = 0.0
        speeds = []
        for a, b in zip(rs, rs[1:]):
            step = math.hypot(float(b['x']) - float(a['x']), float(b['y']) - float(a['y']))
            dist += step
            v_meas = step / 0.2 * (1.0 / max((sim1 - sim0) / max(wall1 - wall0, 1e-9), 1e-9))   # m per sim second
            vn, vs, vf = float(b['v_nav']), float(b['v_smooth']), float(b['v_final'])
            speeds.append(v_meas)
            if v_meas > 0.05:
                cats['moving'] += 1
                if vn > 0.3 and vf < 0.6 * vn:
                    key = b['monitor'] or 'smoother/other'
                    slow_reason[key] = slow_reason.get(key, 0) + 1
            elif abs(vn) < 0.02:
                cats['cmd_zero_at_controller'] += 1
            elif abs(vs) < 0.02:
                cats['smoother_zero'] += 1
            elif abs(vf) < 0.02:
                cats['monitor_zero'] += 1
            else:
                cats['chain_ok_not_moving'] += 1
        n = max(sum(cats.values()), 1)
        mv = [s for s in speeds if s > 0.05]
        print(f'\nrobot {k}: {len(rs)} samples, path {dist:.1f} m, mean speed while moving '
              f'{sum(mv) / max(len(mv), 1):.2f} m/s (sim time), nearest other robot min '
              f'{min((float(r["nearest_robot"]) for r in rs if r["nearest_robot"]), default=float("nan")):.2f} m')
        for c, v in cats.items():
            print(f'   {c:24s} {100 * v / n:5.1f} %')
        if slow_reason:
            print('   moving but final << controller request, by monitor state:', slow_reason)
        mon_states = {}
        for r in rs:
            if r['monitor'] and float(r['v_final']) < 0.02 and float(r['v_nav']) > 0.1:
                mon_states[r['monitor']] = mon_states.get(r['monitor'], 0) + 1
        if mon_states:
            print('   controller asked to move, final zero, monitor state:', mon_states)


if __name__ == '__main__':
    if len(sys.argv) >= 4 and sys.argv[1] == 'record':
        record(sys.argv[2], int(sys.argv[3]), float(sys.argv[4]) if len(sys.argv) > 4 else 240.0)
    elif len(sys.argv) == 3 and sys.argv[1] == 'analyze':
        analyze(sys.argv[2])
        analyze_events(sys.argv[2])
    else:
        print(__doc__)
