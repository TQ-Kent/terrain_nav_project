"""Builds the Nav2 parameter file for one run: nav2_params.yaml + the shared settings in config/nav.yaml."""
import copy
import os
import tempfile

import yaml

# names used on the command line -> plugin names in nav2_params.yaml
PLUGINS = {'planner': {'NavFn': 'GridBased', 'Smac2D': 'Smac2D', 'SmacHybrid': 'SmacHybrid', 'ThetaStar': 'ThetaStar'},
           'controller': {'DWB': 'FollowPath', 'RPP': 'RPP', 'MPPI': 'MPPI', 'Graceful': 'Graceful'}}

# controllers that are our teammate's Python code (ros2_ws/src/team_controllers), not Nav2 plugins
TEAM_CONTROLLERS = ('AdaptiveHybrid', 'VO_TTC', 'StopWait', 'VFH', 'APF', 'PurePursuit', 'Swerve',
                    'AdaptiveSwerve')


def plugin_name(kind, name):
    if name not in PLUGINS[kind]:
        raise ValueError(f"unknown {kind} '{name}': use one of {', '.join(PLUGINS[kind])}")
    return PLUGINS[kind][name]


def load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def merged(config_path, overrides=''):
    """config/nav.yaml with 'a.b=1,c.d=2' overrides applied."""
    cfg = load(config_path)
    for item in filter(None, (o.strip() for o in overrides.split(','))):
        key, _, value = item.partition('=')
        *parents, last = key.strip().split('.')
        if not parents or parents[0] not in cfg:
            raise KeyError(f"unknown setting '{key}' in override '{item}'")
        node = cfg
        for part in parents:
            node = node.setdefault(part, {})
        node[last] = yaml.safe_load(value)
    return cfg


def _write(params, path):
    with open(path, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)
    return path


def nav2_params(base_path, cfg):
    """Write a temporary copy of the Nav2 params with the settings in; returns its path."""
    p = load(base_path)
    speed, tolerance = cfg['speed'], cfg['tolerance']
    v, reverse, w = float(speed['max_linear']), float(speed['max_reverse']), float(speed['max_angular'])
    a, aw = float(speed['linear_accel']), float(speed['angular_accel'])

    # every controller names its speed limits differently
    c = p['controller_server']['ros__parameters']
    c['FollowPath'].update(max_vel_x=v, max_speed_xy=v, max_vel_theta=w,
                           acc_lim_x=a, decel_lim_x=-a, acc_lim_theta=aw, decel_lim_theta=-aw)
    c['MPPI'].update(vx_max=v, vx_min=-reverse, wz_max=w)
    c['RPP'].update(desired_linear_vel=v, rotate_to_heading_angular_vel=w, max_angular_accel=aw)
    c['Graceful'].update(v_linear_max=v, v_angular_max=w)
    p['velocity_smoother']['ros__parameters'].update(
        max_velocity=[v, 0.0, w], min_velocity=[-reverse, 0.0, -w],
        max_accel=[a, 0.0, aw], max_decel=[-a, 0.0, -aw])

    # the collision monitor looks a time ahead; keep the distance it looks constant when the speed changes
    p['collision_monitor']['ros__parameters']['FootprintApproach']['time_before_collision'] = \
        round(max(0.4, float(speed['collision_lookahead']) / v), 3)

    c['general_goal_checker'].update(xy_goal_tolerance=float(tolerance['xy']),
                                     yaw_goal_tolerance=float(tolerance['yaw']))
    c['FollowPath']['xy_goal_tolerance'] = float(tolerance['xy'])
    c['progress_checker'].update(required_movement_radius=float(tolerance['progress_radius']),
                                 movement_time_allowance=float(tolerance['progress_time']))

    # 0 = keep the value in nav2_params.yaml
    for name in ('local_costmap', 'global_costmap'):
        node = p[name][name]['ros__parameters']
        if cfg['costmap']['robot_radius']:
            node['robot_radius'] = float(cfg['costmap']['robot_radius'])
        for key in ('inflation_radius', 'cost_scaling_factor'):
            if cfg['costmap'][key]:
                node['inflation_layer'][key] = float(cfg['costmap'][key])

    # algorithm.<name>.<parameter>: any parameter of one planner or controller
    for name, values in (cfg.get('algorithm') or {}).items():
        kind = next((k for k in PLUGINS if name in PLUGINS[k]), None)
        if kind is None:
            raise KeyError(f"unknown planner or controller '{name}'")
        target = p[f'{kind}_server']['ros__parameters'][PLUGINS[kind][name]]
        for key, value in values.items():
            # Nav2 refuses an int where it expects a double, and YAML reads '4' as an int
            if isinstance(target.get(key), float) and type(value) is int:
                value = float(value)
            target[key] = value

    return _write(p, os.path.join(tempfile.gettempdir(), f'terrain_nav_params_{os.getpid()}.yaml'))


def default_algorithms(params_path, planner, controller):
    """Put the chosen plugins (names from plugin_name) behind the behavior tree's defaults, in place.

    The tree always calls 'GridBased' and 'FollowPath', so copying the chosen settings there selects the pair."""
    p = load(params_path)
    for server, default, chosen in (('controller_server', 'FollowPath', controller),
                                    ('planner_server', 'GridBased', planner)):
        ros = p[server]['ros__parameters']
        if chosen != default:
            ros[default] = copy.deepcopy(ros[chosen])
    return _write(p, params_path)
