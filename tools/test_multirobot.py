#!/usr/bin/env python3
"""End-to-end 3-robot test: Unity in batch-mode Play + bringup_multirobot, pass when every task is done.

    source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/test_multirobot.py [--timeout 480] [--min-done 10]

Default: the Unity editor must be closed. --editor presses Play in the open editor instead (com.unity.pipeline). Logs go to unity_project/Logs/multirobot_*.log.
"""
import argparse
import os
import signal
import socket
import subprocess
import sys
import time

# same variables as bringup_multirobot.launch.py; set before rclpy starts
os.environ.update(ROS_DOMAIN_ID='44', ROS_LOCALHOST_ONLY='0', ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET')

import rclpy  # noqa: E402
import yaml  # noqa: E402
from rosgraph_msgs.msg import Clock  # noqa: E402
from terrain_multirobot_msgs.msg import TaskDone  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
UNITY = os.environ.get('UNITY', os.path.expanduser('~/Unity/Hub/Editor/6000.0.84f1/Editor/Unity'))
LOGS = os.path.join(ROOT, 'unity_project', 'Logs')
ROBOTS = 3


def stop(proc):
    """Signal the whole process group: ros2 launch children can outlive the launch itself."""
    for sig, wait in ((signal.SIGINT, 20), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(wait)
            time.sleep(2)
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            pass


SCENE = 'Assets/Scenes/Maze_big10_s301_3robots.unity'


def editor(*args):
    """Run a Pipeline command on the open editor; raises when it fails."""
    return subprocess.run(['unity', 'command', '--project-path', os.path.join(ROOT, 'unity_project'), *args],
                          check=True, capture_output=True, text=True, timeout=120).stdout


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--timeout', type=float, default=480.0, help='wall seconds after the launch starts')
    ap.add_argument('--min-done', type=int, help='tasks needed to pass (default: all)')
    ap.add_argument('--editor', action='store_true', help='use the already open Unity editor')
    a = ap.parse_args()

    tasks_file = os.path.join(ROOT, 'ros2_ws/src/terrain_multirobot/config/tasks_big.yaml')
    with open(tasks_file) as f:
        total = len(yaml.safe_load(f)['tasks'])
    need = total if a.min_done is None else a.min_done

    with socket.socket() as s:
        if s.connect_ex(('127.0.0.1', 10000)) == 0:
            sys.exit('port 10000 is already in use: stop the other ros_tcp_endpoint first')
    os.makedirs(LOGS, exist_ok=True)
    launch_log = os.path.join(LOGS, 'multirobot_launch.log')

    rclpy.init()
    node = rclpy.create_node('multirobot_test')
    done, clock = {}, []
    node.create_subscription(TaskDone, '/cbba/done', lambda m: done.setdefault(m.task_id, m.robot_id), 20)
    node.create_subscription(Clock, '/clock', lambda m: clock.append(1) if not clock else None, 10)

    if a.editor:
        scenes = editor('scene', 'list_open')
        if '"isDirty":true' in scenes:
            sys.exit('the open scene has unsaved changes: save or discard them first')
        if SCENE not in scenes:
            editor('scene', 'open', '--path', SCENE)

    procs = []
    try:
        with open(launch_log, 'w') as log:
            procs.append(subprocess.Popen(
                ['ros2', 'launch', 'terrain_multirobot', 'bringup_multirobot.launch.py', f'robots:={ROBOTS}',
                 'profile:=reliable', f'layout:={ROOT}/tools/mazes/maze_big10_s301.txt',
                 'tasks:=tasks_big.yaml', 'bundle:=4'],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        start = time.time()
        # Unity right after the endpoint: the TF relays start 8 s into the launch and need /tf to exist
        if a.editor:
            editor('editor.playmode', 'start')
        else:
            procs.append(subprocess.Popen(
                [UNITY, '-batchmode', '-nographics', '-projectPath', os.path.join(ROOT, 'unity_project'),
                 '-executeMethod', 'TerrainNavigation.EditorTools.PlayScene.Run', '-scene', SCENE,
                 '-logFile', os.path.join(LOGS, 'multirobot_unity.log')],
                start_new_session=True))

        finished = 0
        while time.time() - start < a.timeout and len(done) < total and finished < ROBOTS:
            rclpy.spin_once(node, timeout_sec=1.0)
            if any(p.poll() is not None for p in procs):
                print('FAIL: Unity or the launch exited early (is the editor open?)')
                break
            if not clock and time.time() - start > 180:
                print('FAIL: no /clock from Unity after 180 s')
                break
            with open(launch_log, errors='replace') as f:
                finished = f.read().count('finished all tasks')
        for _ in range(20):   # drain the last TaskDone messages
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        for p in reversed(procs):
            stop(p)
        if a.editor:
            editor('editor.playmode', 'stop')

    ok = len(done) >= need
    print(f'{"PASS" if ok else "FAIL"}: {len(done)}/{total} tasks done (need {need}) in {time.time() - start:.0f} s;'
          f' task->robot {dict(sorted(done.items()))}; logs in {LOGS}')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
