# Terrain Nav: robot fleet inspection of a power plant

Three TurtleBot3 robots in a Unity 6 plant site share inspection tasks (CBBA allocation) and drive them with
ROS 2 Jazzy / Nav2, steering around each other and the walking workers.

```
Unity (robots, lidar, TF, odometry) <-> ROS-TCP-Endpoint <-> Nav2 per robot + CBBA agents -> cmd_vel -> Unity
```

## Setup

```bash
git clone --recurse-submodules <repo> && cd terrain_nav_project
python3 tools/import_plant_site.py /path/to/Final_map.zip   # art is not in git
cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install && source install/setup.bash
```
Open `unity_project` in Unity 6000.0.84f1 and run **TerrainNav > Build Plant Yard (3 robots)**.

## Run

Press Play, then `ros2 launch terrain_multirobot bringup_multirobot.launch.py profile:=reliable` (opens RViz; `rviz:=false` to skip),
or hands-free with the editor open: `python3 tools/test_multirobot.py --editor`.

Details: [docs/MULTIROBOT.md](docs/MULTIROBOT.md). Sources: [docs/CREDITS.md](docs/CREDITS.md).
