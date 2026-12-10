"""Several Unity robots, one Nav2 stack each, and CBBA task allocation between them.

Prerequisite: Unity scene built with TerrainNav > Build Plant Yard (3 robots), in Play.
  ros2 launch terrain_multirobot bringup_multirobot.launch.py profile:=reliable

Shared: ROS-TCP-Endpoint, /map from a map server (the site is known in this version), map->odom identity,
task list. Per robot k (namespace robotK): TF relay (and peer obstacles), Nav2, CBBA agent.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, PushRosNamespace, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

from terrain_multirobot.task_publisher_node import load_tasks
from terrain_nav_bringup import maze_config


# Nav2 servers this project uses. navigation_launch.py also starts route, waypoint and docking servers that nothing here
# calls; with three robots they cost CPU (load average ~9, controllers at 5-7 Hz instead of 10 Hz).
LEAN_SERVERS = [
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', []),
]


def lean_nav2(ns, params):
    """Same nodes, remappings and parameter handling as nav2_bringup's navigation_launch.py, minus the unused servers."""
    configured = ParameterFile(RewrittenYaml(source_file=params, root_key=ns, param_rewrites={'autostart': 'true'},
                                             convert_types=True), allow_substs=True)
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    nodes = [SetParameter('use_sim_time', True)]
    for package, executable, extra in LEAN_SERVERS:
        nodes.append(Node(package=package, executable=executable, name=executable, output='screen',
                          parameters=[configured], arguments=['--ros-args', '--log-level', 'info'],
                          remappings=tf + extra))
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', output='screen',
                      parameters=[{'autostart': True, 'node_names': [e for _, e, _ in LEAN_SERVERS]}]))
    return nodes


def _setup(context):
    arg = lambda n: context.launch_configurations.get(n, '')
    n = int(arg('robots') or 3)
    lean = (arg('lean') or 'true').lower() != 'false'
    mr_dir = get_package_share_directory('terrain_multirobot')
    bringup_dir = get_package_share_directory('terrain_nav_bringup')
    nav_dir = get_package_share_directory('terrain_navigation')

    tasks = arg('tasks') or 'tasks_plant.yaml'
    if not os.path.isabs(tasks):
        tasks = os.path.join(mr_dir, 'config', tasks)

    # room for every task: a robot never bids again after its bundle is driven
    bundle = int(arg('bundle') or math.ceil(len(load_tasks(tasks)) / n))

    config_path = os.path.join(bringup_dir, 'config', 'nav.yaml')
    overrides = maze_config.profile_overrides(config_path, arg('profile'))
    # wall clearance: paths that hug walls (nearest lidar 0.17-0.23 m) got the robots held by the Collision Monitor;
    # wider inflation plus a higher Smac2D cost weight keeps them in the corridor middle (docs/MULTIROBOT.md)
    overrides += ['costmap.inflation_radius=0.7', 'planner.Smac2D.cost_travel_multiplier=4']
    overrides += [o for o in arg('set').split(',') if o.strip()]
    # the 'reliable' profile was tuned for Smac2D + RPP, so those are the defaults here (not the config file's)
    overrides += [f"algorithms.planner={arg('planner') or 'Smac2D'}", f"algorithms.controller={arg('controller') or 'RPP'}"]
    cfg = maze_config.merged(config_path, overrides)
    print(f'[bringup_multirobot] {n} robots, tasks {tasks}, overrides {overrides}')

    map_yaml = arg('map') or os.path.join(mr_dir, 'maps', 'plant_yard.yaml')
    base = maze_config.nav2_params(os.path.join(nav_dir, 'config', 'nav2_params_maze.yaml'), cfg['speed'],
                                  cfg.get('tolerance'), costmap=cfg.get('costmap'), rpp=cfg.get('rpp'),
                                  planner=cfg.get('planner'))

    actions = [
        Node(package='ros_tcp_endpoint', executable='default_server_endpoint', name='ros_tcp_endpoint',
             output='screen', parameters=[{'ROS_IP': '0.0.0.0', 'ROS_PORT': 10000}]),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml, 'use_sim_time': True}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
             output='screen', parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['map_server']}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'], parameters=[{'use_sim_time': True}]),
        Node(package='terrain_multirobot', executable='task_publisher', name='task_publisher', output='screen',
             parameters=[{'tasks_file': tasks, 'use_sim_time': True}]),
    ]
    if (arg('rviz') or 'true').lower() != 'false':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            arguments=['-d', os.path.join(mr_dir, 'rviz', 'multirobot.rviz')],
                            parameters=[{'use_sim_time': True}]))
    for k in range(n):
        ns = f'robot{k}'
        params = maze_config.default_algorithms(maze_config.namespace_params(base, ns),
                                                cfg['algorithms']['planner'], cfg['algorithms']['controller'])
        actions += [
            Node(package='terrain_multirobot', executable='tf_relay', name=f'tf_relay_{ns}', output='screen',
                 parameters=[{'namespace': ns, 'use_sim_time': True}]),
            # navigation_launch.py only uses `namespace` to rewrite the params file; the nodes need the push.
            GroupAction([PushRosNamespace(ns)] + (lean_nav2(ns, params) if lean else [
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(
                        get_package_share_directory('nav2_bringup'), 'launch', 'navigation_launch.py')),
                    launch_arguments={'namespace': ns, 'use_sim_time': 'true', 'params_file': params,
                                      'autostart': 'true'}.items())])),
            # no start delay: the agent retries goals until Nav2 accepts them
            Node(package='terrain_multirobot', executable='cbba_agent', name='cbba_agent', namespace=ns,
                 output='screen', parameters=[{
                     'robot_id': k, 'num_robots': n, 'namespace': ns, 'base_frame': f'{ns}/base_link',
                     'speed': float(cfg['speed']['max_linear']), 'max_bundle': bundle,
                     'use_sim_time': True}]),
        ]
    return actions


def generate_launch_description():
    helps = {'robots': 'number of robots (default 3)', 'lean': 'true (default) starts only the Nav2 servers used here; false = stock navigation_launch.py', 'bundle': 'max tasks per robot (CBBA bundle size, default ceil(tasks/robots))', 'map': 'Nav2 map YAML matching the Unity scene (default: plant_yard)', 'tasks': 'tasks YAML (default tasks_plant.yaml)',
             'profile': "profile from nav.yaml, e.g. 'reliable'", 'planner': 'default Smac2D', 'controller': 'default RPP', 'set': 'comma-separated config overrides',
             'rviz': 'true (default) opens RViz; false for headless runs'}
    args = [DeclareLaunchArgument(k, default_value='', description=v) for k, v in helps.items()]
    # ROS_LOCALHOST_ONLY (used by the single-robot launch) breaks discovery once ~60 processes run: Fast DDS then only
    # looks at the first few localhost participant ids, so later processes (relays, agents) never see each other.
    # Use multicast on a dedicated domain instead; processes you start by hand need the same two variables.
    env = [SetEnvironmentVariable('ROS_DOMAIN_ID', '44'), SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0'),
           SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET')]
    return LaunchDescription(env + args + [OpaqueFunction(function=_setup)])
