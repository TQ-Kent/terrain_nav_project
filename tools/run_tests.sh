#!/usr/bin/env bash
# ROS tests then Unity EditMode tests. Close the Unity editor first. UNITY=<path> overrides the editor.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
UNITY=${UNITY:-$HOME/Unity/Hub/Editor/6000.0.84f1/Editor/Unity}
status=0

cd "$root/ros2_ws"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-skip ros_tcp_endpoint terrain_navigation   # the latter is only a params file, no tests
colcon test-result --test-result-base build/terrain_nav_bringup --verbose || status=1

# no -quit: it would exit before the tests run
"$UNITY" -batchmode -nographics -projectPath "$root/unity_project" -runTests -testPlatform EditMode \
  -testResults "$root/unity_project/Logs/editmode-results.xml" -logFile "$root/unity_project/Logs/editmode.log" || status=1
grep -m1 -o '<test-run[^>]*' "$root/unity_project/Logs/editmode-results.xml" || status=1
exit $status
