"""One robot, one scenario, one planner + controller.

  ros2 launch terrain_nav_bringup bringup.launch.py scenario:=normal planner:=Smac2D controller:=RPP
  sim:=unity instead starts the bridge: press Play in Assets/Scenes/Scenario.unity (same scenario).

RViz's "2D Goal Pose" tool sends the robot somewhere; the scenario's own goal is used by tools/benchmark.py.
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch_ros.actions import Node, SetParameter
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml

from terrain_nav_bringup import nav_config, scenario

# only the Nav2 servers used here; cmd_vel goes controller -> smoother -> collision monitor -> robot
SERVERS = [
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_smoother', 'smoother_server', []),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
    ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', []),
]


def _setup(context):
    arg = context.launch_configurations.get
    share = get_package_share_directory('terrain_nav_bringup')
    config = os.path.join(share, 'config', 'nav.yaml')
    cfg = nav_config.merged(config, arg('set'))
    planner = nav_config.plugin_name('planner', arg('planner'))
    # a team controller is our own node; Nav2 still runs RPP beside it (goal check, replanning) with its output unused
    team = arg('controller') in nav_config.TEAM_CONTROLLERS
    controller = nav_config.plugin_name('controller', 'RPP' if team else arg('controller'))
    if team:
        cfg['algorithm'].setdefault('RPP', {})['use_collision_detection'] = False   # or it aborts trips it is not driving
    scenario_file = scenario.path_of(arg('scenario'))
    world = scenario.load(scenario_file)
    if arg('map') == 'false':
        world = dict(world, boxes=[], circles=[])    # same size, all free: the planner has to find every wall with the lidar
    map_yaml = scenario.write_map(world, tempfile.mkdtemp(prefix='scenario_map_'))
    base = os.path.join(get_package_share_directory('terrain_navigation'), 'config', 'nav2_params.yaml')
    params = nav_config.nav2_params(base, cfg)
    nav_config.default_algorithms(params, planner, controller)
    print(f'[bringup] scenario {scenario_file}, planner {planner}, controller {controller}, sim {arg("sim")}')

    sim_time = {'use_sim_time': True}
    if arg('sim') == 'unity':
        actions = [Node(package='ros_tcp_endpoint', executable='default_server_endpoint', output='screen',
                        parameters=[{'ROS_IP': '0.0.0.0', 'ROS_PORT': 10000}])]
    elif arg('sim') == 'python':
        actions = [Node(package='python_sim', executable='sim', output='screen',
                        parameters=[{'scenario': scenario_file}])]
    else:
        raise RuntimeError(f"sim must be 'python' or 'unity', not '{arg('sim')}'")

    if arg('nav') == 'true':
        configured = ParameterFile(RewrittenYaml(source_file=params, param_rewrites={}, convert_types=True),
                                   allow_substs=True)
        actions += [
            Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                 parameters=[{'yaml_filename': map_yaml}, sim_time]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
                 output='screen', parameters=[{'autostart': True, 'node_names': ['map_server']}, sim_time]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 arguments=['--frame-id', 'map', '--child-frame-id', 'odom'], parameters=[sim_time]),
            SetParameter('use_sim_time', True),
        ]
        for package, name, remaps in SERVERS:
            if team and name in ('controller_server', 'behavior_server'):
                remaps = [('cmd_vel', 'cmd_vel_unused')]
            actions.append(Node(package=package, executable=name, name=name, output='screen', parameters=[configured],
                                remappings=remaps))
        if team:
            actions.append(Node(package='team_controllers', executable='controller', output='screen',
                                parameters=[{'controller': arg('controller'),
                                             'max_speed': float(cfg['speed']['max_linear']),
                                             'max_turn': float(cfg['speed']['max_angular'])}, sim_time]))
        actions.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                            name='lifecycle_manager_navigation', output='screen',
                            parameters=[{'autostart': True, 'node_names': [e for _, e, _ in SERVERS]}]))
    if arg('adaptive') == 'true':
        actions.append(Node(package='terrain_nav_bringup', executable='adaptive', output='screen',
                            parameters=[sim_time]))
    if arg('auto_goal') in ('true', 'repeat'):
        actions.append(Node(package='terrain_nav_bringup', executable='auto_goal', output='screen',
                            parameters=[{'scenario': scenario_file, 'repeat': arg('auto_goal') == 'repeat'}]))
    if arg('rviz') == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', output='screen', parameters=[sim_time],
                            arguments=['-d', os.path.join(share, 'rviz', 'nav.rviz')]))
    return actions


def generate_launch_description():
    args = [('scenario', 'normal', 'name in scenarios/ or path to a .json'),
            ('sim', 'python', 'python or unity'),
            ('planner', 'Smac2D', 'NavFn, Smac2D, SmacHybrid or ThetaStar'),
            ('controller', 'RPP', 'DWB, RPP, MPPI, Graceful, or one of ' + ', '.join(nav_config.TEAM_CONTROLLERS)),
            ('rviz', 'true', 'open RViz'),
            ('nav', 'true', 'false = simulator only'),
            ('map', 'true', 'false = the planner starts with an empty map and only knows what the lidar has seen'),
            ('adaptive', 'false', 'safety distance follows the free space (adaptive.py)'),
            ('auto_goal', 'false', "'true': drive to the map's own goal without a click; 'repeat': endless trips to random goals (the demo)"),
            ('set', '', 'comma-separated overrides of config/nav.yaml')]
    # one ROS domain, this computer only: other robots on the network cannot disturb a measurement
    # (benchmark.py runs several simulators at once, each in its own domain: set ROS_DOMAIN_ID before it starts)
    env = [SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID', '44')),
           SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
           SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '0')]
    declared = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
    return LaunchDescription(env + declared + [OpaqueFunction(function=_setup)])
