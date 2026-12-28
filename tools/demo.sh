#!/usr/bin/env bash
# The demo: a controller with NavFn drives endless trips among moving obstacles, with its decisions shown live.
#   tools/demo.sh            6 movers in Unity (open the project in the Unity editor first)
#   tools/demo.sh 10         10 movers
#   tools/demo.sh dense      20 posts and 7 movers
#   tools/demo.sh 6 python   Python simulator with RViz instead of Unity
#   tools/demo.sh dense unity VO_TTC   another controller (default: AdaptiveHybrid)
#   tools/demo.sh dense unity AdaptiveHybrid map:=false   anything after that goes to the launch: here the planner gets no map
# Stop with Ctrl-C.
set -eo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
map=demo_${1:-6}
sim=${2:-unity}
source /opt/ros/jazzy/setup.bash
source "$root/ros2_ws/install/setup.bash"
args=(scenario:=$map planner:=NavFn controller:=${3:-AdaptiveHybrid} auto_goal:=repeat "${@:4}")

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
