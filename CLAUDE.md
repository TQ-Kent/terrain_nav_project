# terrain_nav_project

Unity (6000.0.84f1) plant-site simulation with 3 robots driven by ROS 2 Jazzy / Nav2 and CBBA task allocation.

## Layout
- `ros2_ws/src/`: `terrain_multirobot[_msgs]` (launch, agents, `maps/`, tasks), `terrain_navigation` (Nav2 params),
  `terrain_nav_bringup` (`config/nav.yaml`, parameter generation), `ROS-TCP-Endpoint` (submodule)
- `unity_project/Assets/`: `Scripts/` (asmdef `TerrainNav.Runtime`), `Editor/BuildPlantYard.cs`, `Tests/EditMode/`
- `Assets/PlantSite/` and `Scenes/PlantYard.unity` are generated and ignored: never commit the art (public repo)

## Commands
```bash
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch terrain_multirobot bringup_multirobot.launch.py profile:=reliable   # Unity in Play
tools/run_tests.sh      # colcon tests + Unity EditMode tests; Unity editor must be closed
python3 tools/test_multirobot.py --editor   # 3-robot end-to-end in the open editor; source ros2_ws first
```

## Rules
- `terrain_multirobot/cbba/` is vendored reference code: keep it unchanged.
- Edit scenes through the Unity Editor or its builder script, not by hand.
- Tune behaviour in `config/nav.yaml` / `set:=section.key=value`.
