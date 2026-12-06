import math
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_WS_SRC = next((p for p in ('/ws/src/drona_swarm', '/ws/src')
                if os.path.isdir(os.path.join(p, 'cam_testing'))), '/ws/src')


def _from_drones_yaml(path, name, host=''):
    import yaml
    if not re.fullmatch(r'pluto_[1-8]', name):
        raise ValueError(f'drone {name!r}: use the full name pluto_1 .. pluto_8 (as in drones.yaml)')
    if not os.path.isfile(path):
        raise FileNotFoundError(f'{name} needs {path} (pluto_swarm_bridge package)')
    by_name = {str(d.get('name')): d for d in (yaml.safe_load(open(path)) or {}).get('drones') or []}
    if name not in by_name:
        raise ValueError(f"{name} is not in {path} (have {', '.join(by_name)})")
    e = by_name[name]
    ip = host or str(e.get('ip') or '')
    if not ip:
        raise ValueError(f'{name} has no ip in {path}: run pluto_wifi_setup.py --check --write-ips '
                         f'(or give host:=<ip>)')
    return name, ip, int(e.get('port', 23)), (int(e.get('trim_roll', 0)), int(e.get('trim_pitch', 0)))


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

    params = arg('params')
    drone = arg('drone').strip().strip('/')
    dfile = []
    ns = 'pluto_1'
    base = {}
    over = {}
    if drone:
        ns, host, port, trims = _from_drones_yaml(arg('drones_file'), drone, arg('host').strip())
        base = {'drone_ns': ns, 'host': host, 'port': port, 'trim_roll': trims[0], 'trim_pitch': trims[1]}
        path = os.path.join(arg('drones_dir'), f'{ns}.yaml')
        dfile = [path] if os.path.isfile(path) else []
        print(f'[hw_hover] {ns} at {host}:{port}, trims {trims}'
              f'{f", plus {path}" if dfile else ""}')
    impl = arg('impl').lower()
    if impl != 'python':
        raise ValueError(f"impl:={impl}? only impl:=python: magis_controller_cpp (the C++ port) was removed from this repo")
    pkg = 'magis_ros_controller'
    if arg('host').strip():
        over['host'] = arg('host').strip()
    pnp = {
        'whycon_frame': 'arena',
        'whycon_topic': '/whycode_node/markers_arena',
        'arena_offset_x': float(arg('arena_offset_x')),
        'arena_offset_y': float(arg('arena_offset_y')),
        'arena_swap_xy': True,
        'arena_sign_x': 1.0,
        'arena_sign_y': -1.0,
        'arena_sign_z': 1.0,
        'marker_match_radius': 1.5,
    }
    if impl == 'cpp':
        pnp.update({'whycon_topic': '/whycode_node/markers', 'pnp_calib': arg('pnp_calib')})
    tof_remap = [] if arg('use_tof') == 'true' else [(f'/{ns}/tof', f'/{ns}/tof_unused')]
    yaw_ref = {'whycon_angle_ref': float(arg('yaw_ref'))} if arg('yaw_ref').strip() else {}
    target_z = float(arg('target_z'))
    wp_text = arg('waypoints').strip()
    waypoints = [float(v) for pt in wp_text.split() for v in pt.split(',')] if wp_text else [0.0, 0.0, target_z]
    if len(waypoints) % 3:
        raise ValueError(f'waypoints must be x,y,z triples separated by spaces, got {wp_text!r}')
    circle = arg('circle').lower() == 'true'
    if circle and wp_text:
        raise ValueError('circle:=true flies its own path: leave waypoints empty')
    est_remap = [(f'/{ns}/tof', f'/{ns}/tof_unused')] if circle else tof_remap
    radius = float(arg('circle_radius'))
    if circle:
        waypoints = [v for k in range(37) for v in (radius * math.cos(k * math.pi / 18),
                                                    radius * math.sin(k * math.pi / 18), target_z)]

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('magis_ros_controller'), 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': '1', 'color_profile': arg('color_profile'),
            'params': os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml'),
        }.items())

    localizer = Node(
        package='cam_testing', executable='arena_pnp_localizer.py', name='arena_pnp_localizer',
        output='screen', emulate_tty=True,
        parameters=[{'calib': arg('pnp_calib')}])

    bridge = Node(
        package=pkg, executable='pluto_msp_bridge', name='pluto_msp_bridge',
        output='screen', emulate_tty=True, parameters=[params, base, *dfile, over])

    estimator = Node(
        package=pkg, executable='state_estimator', name='state_estimator',
        output='screen', emulate_tty=True, parameters=[params, base, *dfile, pnp, yaw_ref, over], remappings=est_remap)

    stabilizer = Node(
        package=pkg,
        executable='pluto_apid_stabilizer' if arg('adaptation') == 'true' else 'pluto_stabilizer',
        name='pluto_stabilizer',
        output='screen', emulate_tty=True,
        parameters=[params, base, *dfile, {'target_x': 0.0, 'target_y': 0.0, 'target_z': target_z,
                             'auto_takeoff': not circle}, over],
        remappings=tof_remap)

    actions = [
        camera, bridge,
        TimerAction(period=float(arg('start_delay')), actions=[estimator]),
        TimerAction(period=float(arg('start_delay')) + 2.0, actions=[stabilizer]),
    ]
    if impl == 'python':
        actions.insert(1, localizer)
    actions.append(TimerAction(period=float(arg('start_delay')), actions=_run_logger(
        context, 'hw_hover', [ns], meas_topic='/whycode_node/markers_arena', frame=pnp, params_file=params, pnp_calib=arg('pnp_calib'),
        targets=[0.0, 0.0, target_z],
        meta=f"magis hw_hover drone={drone or 'hardware.yaml'} adaptation={arg('adaptation')} circle={circle} "
             f"color_profile={arg('color_profile')} hold_time={arg('hold_time')}")))
    if circle:
        formation = Node(
            package='magis_ros_controller', executable='swarm_formation_node', name='swarm_formation',
            output='screen', emulate_tty=True,
            parameters=[params, {
                'drones': [ns], 'formation': 'circle', 'circle_radius': radius,
                'circle_join_nearest': True,
                'line_x': 0.0, 'line_y': 0.0, 'line_z': target_z,
                'wave': True,
                'wave_amplitude': float(arg('wave_amplitude')) if arg('wave').lower() == 'true' else 0.0,
                'wave_period': float(arg('wave_period')), 'wave_cycles': float(arg('wave_cycles')),
                'wave_revolutions': float(arg('wave_revolutions')),
                'hold_s': float(arg('hold_time')), 'land': True,
                'drift_threshold': float(arg('drift_threshold')),
                'v_max': float(arg('circle_v_max')), 'a_max': float(arg('circle_a_max')),
                'geofence_margin': 0.15}])
        actions.append(TimerAction(period=float(arg('start_delay')) + 3.0, actions=[formation]))
    elif arg('mission') == 'true':
        mission = Node(
            package=pkg, executable='mission_node', name='pluto_mission',
            output='screen', emulate_tty=True,
            parameters=[{'drone_ns': ns, 'waypoints': waypoints,
                         'hold_time': float(arg('hold_time')),
                         'tolerance': float(arg('tolerance')),
                         'land_at_end': True}])
        actions.append(TimerAction(period=float(arg('start_delay')) + 3.0, actions=[mission]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('magis_ros_controller')
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'hardware.yaml'),
                              description='Parameter file for bridge, estimator and stabilizer'),
        DeclareLaunchArgument('drone', default_value='',
                              description='pluto_1 .. pluto_8 (full name): router IP, port, trims from drones_file, '
                                          'plus config/drones/<drone>.yaml if it exists (signs, trims, gains). '
                                          'empty = hardware.yaml only (pluto_1, its own hotspot)'),
        DeclareLaunchArgument('drones_file',
                              default_value=os.path.join(_WS_SRC, 'pluto_swarm_bridge', 'config', 'drones.yaml'),
                              description='drones.yaml for drone:=pluto_N (router IP, port, trims)'),
        DeclareLaunchArgument('host', default_value='',
                              description='Drone IP, replaces drones_file / hardware.yaml (192.168.4.1 = its own hotspot)'),
        DeclareLaunchArgument('drones_dir', default_value=os.path.join(share, 'config', 'drones'),
                              description='Folder with the per-drone files'),
        DeclareLaunchArgument('pnp_calib', default_value=os.path.join(_WS_SRC, 'cam_testing', 'arena_pnp.yaml'),
                              description='PnP calibration from cam_testing arena_pnp_calibrate.py'),
        DeclareLaunchArgument('color_profile', default_value='1280,720,30',
                              description='Must match the colour profile used for the PnP calibration'),
        DeclareLaunchArgument('target_z', default_value='0.5', description='Hover height, m'),
        DeclareLaunchArgument('hold_time', default_value='5.0',
                              description='Hover time at each waypoint, s (the last one is followed by landing)'),
        DeclareLaunchArgument('waypoints', default_value='',
                              description='"x,y,z  x,y,z ..." in m (origin arena centre, +X image top, '
                                          '+Y image left); empty = hover at (0, 0, target_z)'),
        DeclareLaunchArgument('circle', default_value='false',
                              description='true: circle + wave mission (1 drone, swarm_formation_node) '
                                          'instead of mission_node / waypoints'),
        DeclareLaunchArgument('circle_radius', default_value='0.6', description='circle: radius, m'),
        DeclareLaunchArgument('wave', default_value='false',
                              description='circle: false = no vertical wave, revolve a flat circle at target_z'),
        DeclareLaunchArgument('wave_amplitude', default_value='0.2',
                              description='circle: wave height above / below target_z, m'),
        DeclareLaunchArgument('wave_period', default_value='4.0',
                              description='circle: wave period, s (stretched to respect v/a/j limits)'),
        DeclareLaunchArgument('wave_cycles', default_value='3.0', description='circle: wave cycles'),
        DeclareLaunchArgument('wave_revolutions', default_value='1.0',
                              description='circle: whole turns around the circle during the wave (+ = CCW, 0 = none)'),
        DeclareLaunchArgument('drift_threshold', default_value='5.0',
                              description='circle: re-plan when the drone is this far off its reference, m '
                                          '(5 = never; re-planning is for keeping a swarm apart)'),
        DeclareLaunchArgument('circle_v_max', default_value='0.15',
                              description='circle: max reference speed per axis, m/s'),
        DeclareLaunchArgument('circle_a_max', default_value='0.3',
                              description='circle: max reference acceleration per axis, m/s^2'),
        DeclareLaunchArgument('tolerance', default_value='0.15',
                              description='Hover timer starts once within this distance of the target, m'),
        DeclareLaunchArgument('arena_offset_x', default_value='-1.295',
                              description='-dist_x/2: origin at the arena centre (2.59 m ArUco arena)'),
        DeclareLaunchArgument('arena_offset_y', default_value='-0.985',
                              description='-dist_y/2: origin at the arena centre (1.97 m ArUco arena)'),
        DeclareLaunchArgument('yaw_ref', default_value='',
                              description='whycon_angle_ref in rad from whycode_yaw_calib (nose to image top); '
                                          'empty = drone must start facing the image top'),
        DeclareLaunchArgument('use_tof', default_value='true',
                              description='true: feed the downward ToF to estimator and stabilizer'),
        DeclareLaunchArgument('impl', default_value='python',
                              description='python only (the C++ port magis_controller_cpp was removed)'),
        DeclareLaunchArgument('adaptation', default_value='false',
                              description='true: adaptive PID gains (pluto_apid_stabilizer)'),
        DeclareLaunchArgument('log', default_value='true',
                              description='true: run_logger (drona_controller, LOGGING.md) + flight report'),
        DeclareLaunchArgument('log_dir', default_value=os.path.join(_WS_SRC, 'logs', 'flights'),
                              description='One run folder per flight: <log_dir>/hw_hover_<time>/'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='false: no mission_node (stabilizer holds target_z until stopped)'),
        DeclareLaunchArgument('start_delay', default_value='4.0',
                              description='s before the estimator starts (camera + MSP link come up first)'),
        OpaqueFunction(function=_nodes),
    ])
