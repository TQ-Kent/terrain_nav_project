# Folders: what is where

Every folder in the working directory. For what each single file does, see [CODE_GUIDE.md](CODE_GUIDE.md).

## In git

| Folder | Contains |
|---|---|
| `.` (top) | `README.md` (setup and commands), `CLAUDE.md` (rules for the AI assistant), `.gitignore`, `.gitmodules` |
| `docs/` | The guides, team tasks, project goals (`idea.md`), `SELECTION.md` (why we test which pairs) and credits |
| `docs/images/` | Pictures used by the guides; `code_*.png` are drawn by `tools/draw_code_maps.py` |
| `tools/` | Benchmark, report, simulator start/stop, Python–Unity comparison, tests, diagram drawing |
| `ros2_ws/` | The ROS 2 workspace; build it from here |
| `ros2_ws/src/python_sim/` | The Python simulator, a stand-in for Unity, and its test |
| `ros2_ws/src/team_controllers/` | A teammate's controllers, one per file, the node that runs them, and their test |
| `ros2_ws/src/terrain_nav_bringup/` | Our main ROS package: launch, maps, settings |
| `…/config/` | `nav.yaml`: settings shared by all algorithms |
| `…/launch/` | The one launch file |
| `…/scenarios/` | The maps, one `.json` each, used by both simulators |
| `…/rviz/` | What RViz shows |
| `…/terrain_nav_bringup/` | Python code: map handling, settings, adaptive distance, auto goal |
| `…/test/` | Python tests |
| `…/resource/` | An empty marker file that ROS needs |
| `ros2_ws/src/terrain_navigation/` | `nav2_params.yaml`: the settings of every Nav2 planner, controller and server |
| `ros2_ws/src/ROS-TCP-Endpoint/` | Unity Technologies' bridge (git submodule). Do not edit |
| `unity_project/Assets/Scripts/` | Unity code: `Clock/`, `Core/`, `Kinematics/` (driving, position), `Scenario/` (builds the map), `Sensors/` (lidar) |
| `unity_project/Assets/Editor/` | The **TerrainNav** menu and the benchmark's Play hook |
| `unity_project/Assets/Scenes/` | The one scene |
| `unity_project/Assets/Prefabs/` | The robot |
| `unity_project/Assets/Materials/` | Colours and the no-friction surface |
| `unity_project/Assets/Resources/` | Unity–ROS connection settings |
| `unity_project/Assets/Settings/` | Rendering settings |
| `unity_project/Assets/Tests/` | Unity code tests |
| `unity_project/Assets/turtlebot3/` | ROBOTIS TurtleBot3 Waffle: only the meshes and materials the robot uses, and its licence file (`package.xml`) |
| `unity_project/Packages/` | Which Unity packages are installed |
| `unity_project/ProjectSettings/` | Unity project settings |

## Only on your computer: made automatically

Git ignores these. They can be deleted when ROS and Unity are closed; they come back.

| Folder | Contains | Comes back when |
|---|---|---|
| `ros2_ws/build/`, `install/`, `log/` | The built ROS packages and build logs | `colcon build` |
| `unity_project/Library/` (about 1.7 GB), `Temp/` | Unity's imported copies and working files | Unity opens the project (slow the first time) |
| `unity_project/Logs/` | Unity and launch logs, and `scenario.txt` (the chosen map) | Next run |
| `unity_project/UserSettings/` | Your Unity window layout | Unity opens (layout resets) |
| `results/` | Benchmark CSV files | **Do not delete:** these are your measurements |
| `__pycache__/` | Python's compiled files | Python runs |
| `.vscode/` | Your editor settings | VS Code |

## Only on your computer: not made automatically

| Folder | Contains | Note |
|---|---|---|
| `unity_project/Build/` (94 MB) | A Unity app built in October | Not used by the current project |
| `unity_project/Assets/PlantSite/` (115 MB) | Art for the archived multi-robot demo | Never commit it: third-party art |
| `others/` | Teammates' reports and questionnaires, the reference paper, `Final_map.zip` (346 MB, old map source) | Not in git |
| `.claude/` | AI assistant settings and skills | Not in git |
