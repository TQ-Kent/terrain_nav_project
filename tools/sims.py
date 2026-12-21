"""Start and stop a simulator (Python or Unity) with the ROS launch. Used by benchmark.py and check_parity.py."""
import json
import os
import re
import signal
import socket
import subprocess
import sys
import time

# same variables as bringup.launch.py; must be set before rclpy starts
os.environ.setdefault('ROS_DOMAIN_ID', '44')    # benchmark.py --shard needs another one for each process running at once
os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_LOCALHOST_ONLY='0')

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROJECT = os.path.join(ROOT, 'unity_project')
UNITY = os.environ.get('UNITY', os.path.expanduser('~/Unity/Hub/Editor/6000.0.84f1/Editor/Unity'))
LOGS = os.path.join(PROJECT, 'Logs')
LAUNCH_LOG = os.path.join(LOGS, 'launch.log' if os.environ['ROS_DOMAIN_ID'] == '44' else f'launch_{os.environ["ROS_DOMAIN_ID"]}.log')
SCENE = 'Assets/Scenes/Scenario.unity'


def _stop(proc):
    """Signal the whole process group: ros2 launch children can outlive the launch itself."""
    for sig, wait in ((signal.SIGINT, 20), (signal.SIGKILL, 5)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(wait)
            time.sleep(1)
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            pass


def _editor(*args):
    """Command on an already open Unity editor (com.unity.pipeline)."""
    return subprocess.run(['unity', 'command', '--project-path', PROJECT, *args],
                          check=True, capture_output=True, text=True, timeout=120).stdout


def _editor_state():
    """The editor's status as a dict, or None while it does not answer (starting, reloading)."""
    try:
        return json.loads(re.search(r'\{.*\}', _editor('editor', 'status')).group())
    except (subprocess.SubprocessError, AttributeError, ValueError):
        return None


def _editor_stopped(seconds=120):
    """Wait until the editor answers, is not compiling and is not playing. A play mode left over from the trip before
    (a single `stop` that failed with exit status 6) is stopped here, so that no trip inherits it."""
    end = time.time() + seconds
    while time.time() < end:
        state = _editor_state()
        if state and not state.get('compiling') and not state.get('domainReloadInProgress'):
            if state.get('playMode') == 'stopped':
                return
            try:
                _editor('editor.playmode', 'stop')
            except subprocess.SubprocessError:
                pass
        time.sleep(2)
    raise RuntimeError('the Unity editor did not become ready and stopped in 120 s')


# a program of the simulator or of Nav2, by what its command starts with (not by words in the whole line)
PROGRAMS = ('nav2_', 'python_sim', 'team_controllers', 'ros_tcp_endpoint', 'lifecycle_manager')


def _sweep():
    """Stop programs left over from an earlier trip in this ROS domain: they would answer for the new one."""
    me, domain = os.getpid(), f'ROS_DOMAIN_ID={os.environ["ROS_DOMAIN_ID"]}'.encode()
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/environ', 'rb') as f:
                env = f.read().split(b'\0')
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
            if int(pid) != me and domain in env and argv and (
                    any(p in argv[0] for p in PROGRAMS) or argv[0].endswith('/ros2')
                    or (len(argv) > 1 and argv[1].endswith('/ros2'))):
                os.kill(int(pid), signal.SIGKILL)
        except (OSError, ValueError):
            pass


class Running:
    """`with Running('python', 'normal', planner='Smac2D'):` launches, and cleans up on exit.

    sim='unity' starts Unity in batch mode (editor must be closed), or presses Play in the open editor with editor=True.
    """

    def __init__(self, sim, scenario_file, editor=False, **launch_args):
        self.sim, self.scenario, self.editor, self.args = sim, scenario_file, editor, launch_args
        self.procs = []

    def __enter__(self):
        os.makedirs(LOGS, exist_ok=True)
        _sweep()
        if self.sim == 'unity':
            with socket.socket() as s:
                if s.connect_ex(('127.0.0.1', 10000)) == 0:
                    sys.exit('port 10000 is in use: stop the other ros_tcp_endpoint first')
        args = dict(self.args, sim=self.sim, scenario=self.scenario, rviz=self.args.get('rviz', 'false'))
        with open(LAUNCH_LOG, 'w') as log:
            self.procs.append(subprocess.Popen(
                ['ros2', 'launch', 'terrain_nav_bringup', 'bringup.launch.py'] + [f'{k}:={v}' for k, v in args.items()],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        try:
            if self.sim == 'unity':
                self._start_unity()
        except BaseException:
            self.__exit__()
            raise
        return self

    def _start_unity(self):
        if self.editor:
            # ScenarioLoader reads this file when there is no -scenario argument
            with open(os.path.join(LOGS, 'scenario.txt'), 'w') as f:
                f.write(self.scenario)
            _editor_stopped()
            scenes = _editor('scene', 'list_open')
            if SCENE not in scenes:
                _editor('scene', 'open', '--path', SCENE)
            _editor('editor.playmode', 'start')
        else:
            self.procs.append(subprocess.Popen(
                [UNITY, '-batchmode', '-nographics', '-projectPath', PROJECT,
                 '-executeMethod', 'TerrainNavigation.EditorTools.PlayScene.Run', '-scene', SCENE,
                 '-scenario', self.scenario, '-logFile', os.path.join(LOGS, 'unity.log')],
                start_new_session=True))

    def check(self):
        if any(p.poll() is not None for p in self.procs):
            raise RuntimeError(f'Unity or the launch exited early, see {LOGS} (is the Unity editor open?)')

    def __exit__(self, *_):
        for p in reversed(self.procs):
            _stop(p)
        if self.sim == 'unity' and self.editor:
            try:
                _editor_stopped()
            except RuntimeError:
                pass    # the next trip's start waits again and reports it
