"""Launch a map and Nav2 planner_server with the four-plugin overlay."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    nav2_bringup_dir = get_package_share_directory("nav2_bringup")
    base_params = os.path.join(nav2_bringup_dir, "params", "nav2_params.yaml")
    launch_dir = os.path.dirname(os.path.realpath(__file__))
    plugin_params = os.path.join(launch_dir, "benchmark_plugins.yaml")
    default_map = os.path.expanduser(
        "~/nav2_ws/src/navigation2/tools/planner_benchmarking/100by100_20.yaml"
    )
    map_file = LaunchConfiguration("map")

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=default_map),
        Node(
            package="nav2_map_server", executable="map_server", name="map_server",
            output="screen",
            parameters=[base_params, {"yaml_filename": map_file, "topic_name": "map"}],
        ),
        Node(
            package="nav2_planner", executable="planner_server", name="planner_server",
            output="screen", parameters=[base_params, plugin_params],
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="map_to_odom", output="screen",
            arguments=["--x", "0", "--y", "0", "--z", "0", "--yaw", "0",
                       "--frame-id", "map", "--child-frame-id", "odom"],
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="odom_to_base_link", output="screen",
            arguments=["--x", "0", "--y", "0", "--z", "0", "--yaw", "0",
                       "--frame-id", "odom", "--child-frame-id", "base_link"],
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_planning", output="screen",
            parameters=[{"autostart": True, "node_names": ["map_server", "planner_server"]}],
        ),
    ])
