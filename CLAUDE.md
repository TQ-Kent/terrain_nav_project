# terrain_nav_project (branch baseline/pathfinding)

One robot comparing Nav2 planners and controllers, in a Python simulator and Unity 6000.0.84f1. ROS 2 Jazzy.
The multi-robot plant demo is archived on `archive/multirobot-plant`.

## Layout
- `ros2_ws/src/terrain_nav_bringup/`: `scenarios/*.json`, `scenario.py` (geometry),
  `launch/bringup.launch.py`, `config/nav.yaml`
- `ros2_ws/src/python_sim/`: the Python simulator (`sim.py`)
- `ros2_ws/src/team_controllers/`: a teammate's controllers, one per file; `tools/check_against_teammate.py` compares them
- `ros2_ws/src/terrain_navigation/config/nav2_params.yaml`; `ROS-TCP-Endpoint` is a submodule
- `unity_project/Assets/`: `Scripts/` (asmdef `TerrainNav.Runtime`), `Editor/BuildScenarioScene.cs`, `Tests/EditMode/`
- `data/final_study/`: trips, seeds and driven paths of the final study (the rest of `results/` is not in git)
- `tools/`: `benchmark.py`, `report.py`, `export_study_data.py`, `check_parity.py`, `run_tests.sh`, `draw_code_maps.py`
- `docs/`: `ARCHITECTURE.md` (overview), `CODE_GUIDE.md` (every file), `CONTROLLERS.md` (how each controller decides), `SELECTION.md` (why we test which pairs), `DEVELOPMENT.md` (how to change things)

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

## Keep it readable for a new student
- Take the simplest code that does the job. No options, layers or helpers that nothing uses yet.
- Plain names and short functions; a comment only where the reason is not obvious.
- A change is finished when its docs are updated in the same change:
  - a file added, removed or given a new job: `docs/CODE_GUIDE.md`, and `tools/draw_code_maps.py` if a diagram changes
  - a new way to run, tune or extend something: `docs/DEVELOPMENT.md`
  - a change to how the parts fit together: `docs/ARCHITECTURE.md`
  - setup or commands: `README.md`
