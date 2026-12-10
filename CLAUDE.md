# terrain_nav_project (branch baseline/pathfinding)

One robot comparing Nav2 planners and controllers, in a Python simulator and Unity 6000.0.84f1. ROS 2 Jazzy.
The multi-robot plant demo is archived on `archive/multirobot-plant`.

## Layout
- `ros2_ws/src/terrain_nav_bringup/`: `scenarios/*.json`, `scenario.py` (geometry), `sim.py` (Python simulator),
  `launch/bringup.launch.py`, `config/nav.yaml`
- `ros2_ws/src/terrain_navigation/config/nav2_params.yaml`; `ROS-TCP-Endpoint` is a submodule
- `unity_project/Assets/`: `Scripts/` (asmdef `TerrainNav.Runtime`), `Editor/BuildScenarioScene.cs`, `Tests/EditMode/`
- `tools/`: `benchmark.py`, `report.py`, `check_parity.py`, `run_tests.sh`

## Commands
```bash
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch terrain_nav_bringup bringup.launch.py scenario:=gap planner:=Smac2D controller:=RPP
python3 tools/benchmark.py --scenario gap --trials 1      # add --sim unity for Unity
tools/run_tests.sh      # Unity editor must be closed
```

## Rules
- A change to the robot, lidar or a scenario must be made for both simulators; verify with `tools/check_parity.py`.
- Edit scenes through the Unity Editor or its builder script, not by hand.
- Settings shared by all algorithms go in `config/nav.yaml`, so comparisons stay fair.
- `unity_project/Assets/PlantSite/` (local art from the archived demo) is ignored: never commit it (public repo).
