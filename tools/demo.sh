#!/usr/bin/env bash
# The demo: AdaptiveHybrid with NavFn drives endless trips among moving obstacles, with its decisions shown live.
#   tools/demo.sh            6 movers in Unity (open the project in the Unity editor first)
#   tools/demo.sh 10         10 movers
#   tools/demo.sh 6 python   Python simulator with RViz instead of Unity
# Stop with Ctrl-C.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
map=demo_${1:-6}
sim=${2:-unity}
source /opt/ros/jazzy/setup.bash
source "$root/ros2_ws/install/setup.bash"
args=(scenario:=$map planner:=NavFn controller:=AdaptiveHybrid auto_goal:=repeat)

if [ "$sim" = unity ]; then
    mkdir -p "$root/unity_project/Logs"
    echo "$root/ros2_ws/src/terrain_nav_bringup/scenarios/$map.json" > "$root/unity_project/Logs/scenario.txt"
    # press Play in an open editor once ROS is up; without an editor, press Play yourself
    ( sleep 15
      unity command --project-path "$root/unity_project" editor.playmode start >/dev/null 2>&1 \
          || echo "[demo] press Play in the Unity editor" ) &
    ros2 launch terrain_nav_bringup bringup.launch.py sim:=unity "${args[@]}"
else
    ros2 launch terrain_nav_bringup bringup.launch.py rviz:=true "${args[@]}"
fi
