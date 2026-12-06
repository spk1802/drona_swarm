import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_WS_SRC = next((p for p in ('/ws/src/drona_swarm', '/ws/src')
                if os.path.isdir(os.path.join(p, 'cam_testing'))), '/ws/src')


def _drone_file(drones_dir, ns):
    path = os.path.join(drones_dir, f'{ns}.yaml')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{path} missing: copy config/drones/pluto_2.yaml for {ns} and fill it in')
    with open(path) as fh:
        p = (yaml.safe_load(fh) or {}).get('/**', {}).get('ros__parameters', {})
    for key in ('swarm_host', 'marker_id'):
        if key not in p:
            raise ValueError(f'{path}: {key} is required')
    return path, str(p['swarm_host']), int(p['marker_id'])


def _run_logger(context, name, drones, **kw):
    try:
        from drona_controller.tools.run_logging import launch_run_logger
    except ImportError:
        print(f'[{name}] drona_controller is not installed: no run_logger')
        return []
    return launch_run_logger(context, name, drones, **kw)


def _nodes(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = get_package_share_directory('magis_ros_controller')
    params = arg('params')
    impl = arg('impl').lower()
    if impl != 'python':
        raise ValueError(f"impl:={impl}? only impl:=python: magis_controller_cpp (the C++ port) was removed from this repo")
    pkg = 'magis_ros_controller'
    mission = arg('mission').lower()
    if mission not in ('line', 'circle', 'none'):
        raise ValueError(f"mission must be 'line', 'circle' or 'none', got '{mission}'")

    n = int(arg('n'))
    if n < 1:
        raise ValueError(f'n must be >= 1, got {n}')
    namespaces = [f'pluto_{i + 1}' for i in range(n)]
    drones = [_drone_file(arg('drones_dir'), ns) for ns in namespaces]
    ids = [d[2] for d in drones]
    if len(set(ids)) != n:
        raise ValueError(f'marker_id must differ per drone, got {dict(zip(namespaces, ids))}')
    hosts = [d[1] for d in drones]
    if len(set(hosts)) != n:
        raise ValueError(f'swarm_host must differ per drone, got {dict(zip(namespaces, hosts))}')

    target_z = float(arg('target_z'))
    start_delay = float(arg('start_delay'))
    pnp = {
        'whycon_frame': 'arena',
        'arena_offset_x': float(arg('arena_offset_x')),
        'arena_offset_y': float(arg('arena_offset_y')),
        'arena_swap_xy': True,
        'arena_sign_x': 1.0,
        'arena_sign_y': -1.0,
        'arena_sign_z': 1.0,
        'marker_match_radius': 1.5,
        'reacquire_radius': 5.0,
    }
    router_input = '/whycode_node/markers' if impl == 'cpp' else '/whycode_node/markers_arena'
    if impl == 'cpp':
        pnp['pnp_calib'] = arg('pnp_calib')

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': str(n), 'color_profile': arg('color_profile'),
            'params': os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml'),
        }.items())
    router = Node(
        package='magis_ros_controller', executable='marker_id_router', name='marker_id_router',
        output='screen', emulate_tty=True,
        parameters=[{'drone_namespaces': namespaces, 'marker_ids': ids, 'input_topic': router_input}])
    actions = [camera, router]
    if impl == 'python':
        actions.append(Node(
            package='cam_testing', executable='arena_pnp_localizer.py', name='arena_pnp_localizer',
            output='screen', emulate_tty=True, parameters=[{'calib': arg('pnp_calib')}]))

    estimators, stabilizers = [], []
    loggers = _run_logger(context, 'hw_swarm', namespaces, marker_ids=ids, frame=pnp, params_file=params, pnp_calib=arg('pnp_calib'),
                          meta=f"magis hw_swarm n={n} mission={mission} color_profile={arg('color_profile')}")
    for ns, (dfile, host, _mid) in zip(namespaces, drones):
        est_remap = [(f'/{ns}/tof', f'/{ns}/tof_unused')]
        stab_remap = [] if arg('use_tof') == 'true' else est_remap
        actions.append(Node(
            package=pkg, executable='pluto_msp_bridge', name=f'pluto_msp_bridge_{ns}',
            output='screen', emulate_tty=True,
            parameters=[params, dfile, {'drone_ns': ns, 'host': host}]))
        estimators.append(Node(
            package=pkg, executable='state_estimator', name=f'state_estimator_{ns}',
            output='screen', emulate_tty=True,
            parameters=[params, dfile, pnp, {'drone_ns': ns, 'whycon_topic': f'/{ns}/whycon/markers'}],
            remappings=est_remap))
        stabilizers.append(Node(
            package=pkg,
            executable='pluto_apid_stabilizer' if arg('adaptation') == 'true' else 'pluto_stabilizer',
            name=f'pluto_stabilizer_{ns}', output='screen', emulate_tty=True,
            parameters=[params, dfile, {'drone_ns': ns, 'target_z': target_z, 'auto_takeoff': False}],
            remappings=stab_remap))

    actions += [
        TimerAction(period=start_delay, actions=estimators + loggers),
        TimerAction(period=start_delay + 2.0, actions=stabilizers),
    ]
    if mission == 'none':
        return actions

    wave = arg('wave').lower() == 'true'
    formation = {
        'drones': namespaces, 'formation': mission,
        'line_x': 0.0, 'line_y': 0.0, 'line_z': target_z,
        'line_dir': {'x': 0.0, 'y': 90.0}.get(arg('line_dir').strip().lower(), None)
        if arg('line_dir').strip().lower() in ('x', 'y') else float(arg('line_dir')),
        'delta': float(arg('delta')),
        'circle_radius': float(arg('circle_radius')),
        'circle_join_nearest': True,
        'wave': wave or (mission == 'circle' and float(arg('wave_revolutions')) != 0.0),
        'wave_amplitude': float(arg('wave_amplitude')) if wave else 0.0,
        'wave_period': float(arg('wave_period')), 'wave_cycles': float(arg('wave_cycles')),
        'wave_revolutions': float(arg('wave_revolutions')),
        'hold_s': float(arg('hold_time')), 'land': True,
        'drift_threshold': float(arg('drift_threshold')),
        'v_max': float(arg('v_max')), 'a_max': float(arg('a_max')),
        'geofence_margin': 0.15, 'land_all_on_failsafe': True,
        'start_timeout': 90.0,
    }
    actions.append(TimerAction(period=start_delay + 3.0, actions=[Node(
        package='magis_ros_controller', executable='swarm_formation_node', name='swarm_formation',
        output='screen', emulate_tty=True,
        parameters=[params, formation])]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('magis_ros_controller')
    return LaunchDescription([
        DeclareLaunchArgument('n', default_value='2', description='Number of drones (pluto_1 .. pluto_{n})'),
        DeclareLaunchArgument('mission', default_value='circle',
                              description="Formation: 'line', 'circle', or 'none' (no planner: drones stay on the ground)"),
        DeclareLaunchArgument('target_z', default_value='0.8', description='Formation height, m'),
        DeclareLaunchArgument('hold_time', default_value='10.0', description='Hold the final formation, s, then land'),
        DeclareLaunchArgument('delta', default_value='0.6',
                              description='Gap between neighbours, m (line; circle radius too when circle_radius is 0)'),
        DeclareLaunchArgument('line_dir', default_value='y', description="Line direction: 'x', 'y' or degrees from +x"),
        DeclareLaunchArgument('circle_radius', default_value='0.5', description='Circle radius, m (0 = from delta)'),
        DeclareLaunchArgument('wave', default_value='false', description='true: vertical travelling sine wave'),
        DeclareLaunchArgument('wave_amplitude', default_value='0.2', description='Wave height above / below target_z, m'),
        DeclareLaunchArgument('wave_period', default_value='4.0', description='Wave period, s (stretched to the limits)'),
        DeclareLaunchArgument('wave_cycles', default_value='3.0', description='Wave cycles'),
        DeclareLaunchArgument('wave_revolutions', default_value='1.0',
                              description='Circle: whole turns of the ring (+ = CCW, 0 = none)'),
        DeclareLaunchArgument('v_max', default_value='0.15', description='Planner speed limit per axis, m/s'),
        DeclareLaunchArgument('a_max', default_value='0.3', description='Planner acceleration limit per axis, m/s^2'),
        DeclareLaunchArgument('drift_threshold', default_value='0.25',
                              description='Re-plan when a drone is this far off its reference, m'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'hardware.yaml'),
                              description='Shared parameter file (all drones)'),
        DeclareLaunchArgument('drones_dir', default_value=os.path.join(share, 'config', 'drones'),
                              description='Folder with pluto_<i>.yaml per-drone overrides'),
        DeclareLaunchArgument('pnp_calib', default_value=os.path.join(_WS_SRC, 'cam_testing', 'arena_pnp.yaml'),
                              description='PnP calibration from cam_testing arena_pnp_calibrate.py'),
        DeclareLaunchArgument('color_profile', default_value='1280,720,30',
                              description='Must match the colour profile used for the PnP calibration'),
        DeclareLaunchArgument('arena_offset_x', default_value='-1.295',
                              description='-dist_x/2: origin at the arena centre (2.59 m ArUco arena)'),
        DeclareLaunchArgument('arena_offset_y', default_value='-0.985',
                              description='-dist_y/2: origin at the arena centre (1.97 m ArUco arena)'),
        DeclareLaunchArgument('use_tof', default_value='true',
                              description="false: no ToF for the stabilizers either (estimators never use it here)"),
        DeclareLaunchArgument('impl', default_value='python', description='python only (magis_controller_cpp was removed)'),
        DeclareLaunchArgument('adaptation', default_value='false', description='true: adaptive PID gains'),
        DeclareLaunchArgument('log', default_value='true', description='true: run_logger (drona_controller, LOGGING.md)'),
        DeclareLaunchArgument('log_dir', default_value=os.path.join(_WS_SRC, 'logs', 'flights'),
                              description='Run folder <log_dir>/hw_swarm_<time>/'),
        DeclareLaunchArgument('start_delay', default_value='4.0',
                              description='s before the estimators start (camera + MSP links come up first)'),
        OpaqueFunction(function=_nodes),
    ])
