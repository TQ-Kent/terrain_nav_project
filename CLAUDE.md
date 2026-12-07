# terrain_nav_project

Unity (6000.0.84f1) robot simulation driven by ROS 2 Jazzy / Nav2, single and multi-robot (CBBA).

## Layout
- `ros2_ws/src/`: `terrain_nav_bringup` (launch, `config/maze_test.yaml`), `terrain_navigation` (Nav2/SLAM configs,
  explorer, headless sim), `terrain_speed_governor` (C++), `terrain_multirobot[_msgs]`, `ROS-TCP-Endpoint` (submodule)
- `unity_project/Assets/`: `Scripts/` (asmdef `TerrainNav.Runtime`), `Editor/` (scene builders), `Tests/EditMode/`
- `tools/` benchmarks and analysis; `docs/` (start with `USER_GUIDE.md`, `MULTIROBOT.md`, `GOVERNOR.md`)

## Commands
```bash
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch terrain_nav_bringup bringup_maze_2d.launch.py simulator:=headless goal_x:=10.0 goal_y:=-10.0  # no Unity
ros2 launch terrain_multirobot bringup_multirobot.launch.py robots:=3 profile:=reliable                  # Unity in Play
tools/run_tests.sh      # colcon tests + Unity EditMode tests; Unity editor must be closed
python3 tools/test_multirobot.py --editor   # 3-robot end-to-end in the open editor; source ros2_ws first
```

## Rules
- `terrain_multirobot/cbba/` is vendored reference code: keep it unchanged.
- Edit scenes through the Unity Editor or its batch mode, not by hand.
- Tune behaviour in `maze_test.yaml` / `set:=section.key=value`.
