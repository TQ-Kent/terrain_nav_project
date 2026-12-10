"""Start and stop a simulator (Python or Unity) with the ROS launch. Used by benchmark.py and check_parity.py."""
import os
import signal
import socket
import subprocess
import sys
import time

# same variables as bringup.launch.py; must be set before rclpy starts
os.environ.update(ROS_DOMAIN_ID='44', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_LOCALHOST_ONLY='0')

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROJECT = os.path.join(ROOT, 'unity_project')
UNITY = os.environ.get('UNITY', os.path.expanduser('~/Unity/Hub/Editor/6000.0.84f1/Editor/Unity'))
LOGS = os.path.join(PROJECT, 'Logs')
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


class Running:
    """`with Running('python', 'normal', planner='Smac2D'):` launches, and cleans up on exit.

    sim='unity' starts Unity in batch mode (editor must be closed), or presses Play in the open editor with editor=True.
    """

    def __init__(self, sim, scenario_file, editor=False, **launch_args):
        self.sim, self.scenario, self.editor, self.args = sim, scenario_file, editor, launch_args
        self.procs = []

    def __enter__(self):
        os.makedirs(LOGS, exist_ok=True)
        if self.sim == 'unity':
            with socket.socket() as s:
                if s.connect_ex(('127.0.0.1', 10000)) == 0:
                    sys.exit('port 10000 is in use: stop the other ros_tcp_endpoint first')
        args = dict(self.args, sim=self.sim, scenario=self.scenario, rviz=self.args.get('rviz', 'false'))
        with open(os.path.join(LOGS, 'launch.log'), 'w') as log:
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
            _editor('editor.playmode', 'stop')
