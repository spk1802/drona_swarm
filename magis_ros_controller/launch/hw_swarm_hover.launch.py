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
    impl = arg('impl').lower()
    if impl != 'python':
        raise ValueError(f"impl:={impl}? only impl:=python: magis_controller_cpp (the C++ port) was removed from this repo")
    pkg = 'magis_ros_controller'

    picked = [_from_drones_yaml(arg('drones_file'), d) for d in arg('drones').split()]
    if len({p[0] for p in picked}) != len(picked):
        raise ValueError(f"drones lists a drone twice: {arg('drones')}")
    n = len(picked) if picked else int(arg('n'))
    if n < 1:
        raise ValueError(f'n must be >= 1, got {n}')
    namespaces = [p[0] for p in picked] if picked else [f'pluto_{i + 1}' for i in range(n)]
    hosts = [p[1] for p in picked] if picked else arg('hosts').split()
    if len(hosts) != n:
        raise ValueError(f'hosts must list {n} IPs (one per drone, space separated), got {hosts}')
    ids_text = arg('marker_ids').split()
    marker_ids = [int(v) for v in ids_text] if ids_text else list(range(1, n + 1))
    if picked:
        marker_ids = [int(p[0].split('_')[1]) for p in picked]
    if len(marker_ids) != n or len(set(marker_ids)) != n:
        raise ValueError(f'marker_ids must be {n} unique IDs, got {marker_ids}')
    trims_text = arg('trims').split()
    if trims_text and len(trims_text) != n:
        raise ValueError(f'trims must be {n} "roll,pitch" pairs, got {trims_text}')
    trims = [tuple(int(v) for v in t.split(',')) for t in trims_text]
    if picked:
        trims = [p[3] for p in picked]
    yaw_refs_text = arg('yaw_refs').split()
    if yaw_refs_text and len(yaw_refs_text) != n:
        raise ValueError(f'yaw_refs must list {n} angles (rad, one per drone), got {yaw_refs_text}')
    yaw_refs = [float(v) for v in yaw_refs_text]

    target_z = float(arg('target_z'))
    start_delay = float(arg('start_delay'))
    pnp = {
        'whycon_frame': 'arena',
        'whycon_topic': '',
        'arena_offset_x': float(arg('arena_offset_x')),
        'arena_offset_y': float(arg('arena_offset_y')),
        'arena_swap_xy': True,
        'arena_sign_x': 1.0,
        'arena_sign_y': -1.0,
        'arena_sign_z': 1.0,
        'reacquire_radius': 5.0,
    }
    router_input = '/whycode_node/markers' if impl == 'cpp' else '/whycode_node/markers_arena'
    if impl == 'cpp':
        pnp['pnp_calib'] = arg('pnp_calib')

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('magis_ros_controller'), 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': str(n), 'color_profile': arg('color_profile'),
            'params': os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml'),
        }.items())

    router = Node(
        package='magis_ros_controller', executable='marker_id_router', name='marker_id_router',
        output='screen', emulate_tty=True,
        parameters=[{'drone_namespaces': namespaces, 'marker_ids': marker_ids,
                     'input_topic': router_input}])

    actions = [camera, router]
    if impl == 'python':
        actions.append(Node(
            package='cam_testing', executable='arena_pnp_localizer.py', name='arena_pnp_localizer',
            output='screen', emulate_tty=True, parameters=[{'calib': arg('pnp_calib')}]))

    estimators, stabilizers = [], []
    for i, ns in enumerate(namespaces):
        tof_remap = [] if arg('use_tof') == 'true' else [(f'/{ns}/tof', f'/{ns}/tof_unused')]
        bridge_over = {'drone_ns': ns, 'host': hosts[i]}
        if picked:
            bridge_over['port'] = picked[i][2]
        if trims:
            bridge_over.update({'trim_roll': trims[i][0], 'trim_pitch': trims[i][1]})
        actions.append(Node(
            package=pkg, executable='pluto_msp_bridge', name=f'pluto_msp_bridge_{ns}',
            output='screen', emulate_tty=True, parameters=[params, bridge_over]))
        estimators.append(Node(
            package=pkg, executable='state_estimator', name=f'state_estimator_{ns}',
            output='screen', emulate_tty=True,
            parameters=[params, pnp, {'drone_ns': ns, 'whycon_topic': f'/{ns}/whycon/markers'},
                        {'whycon_angle_ref': yaw_refs[i]} if yaw_refs else {}],
            remappings=tof_remap))
        stabilizers.append(Node(
            package=pkg,
            executable='pluto_apid_stabilizer' if arg('adaptation') == 'true' else 'pluto_stabilizer',
            name=f'pluto_stabilizer_{ns}',
            output='screen', emulate_tty=True,
            parameters=[params, {'drone_ns': ns, 'target_z': target_z, 'auto_takeoff': False}],
            remappings=tof_remap))

    actions += [
        TimerAction(period=start_delay, actions=estimators + _run_logger(
            context, 'hw_swarm_hover', namespaces, marker_ids=marker_ids, frame=pnp, params_file=params, pnp_calib=arg('pnp_calib'),
            meta=f"magis hw_swarm_hover n={n} color_profile={arg('color_profile')}")),
        TimerAction(period=start_delay + 2.0, actions=stabilizers),
    ]
    if arg('mission') == 'true':
        actions.append(TimerAction(period=start_delay + 3.0, actions=[Node(
            package='magis_ros_controller', executable='swarm_hover_node', name='swarm_hover',
            output='screen', emulate_tty=True,
            parameters=[{'drone_namespaces': namespaces, 'target_z': target_z,
                         'hold_time': float(arg('hold_time')),
                         'tolerance': float(arg('tolerance'))}])]))
    return actions


def generate_launch_description():
    share = get_package_share_directory('magis_ros_controller')
    return LaunchDescription([
        DeclareLaunchArgument('drones', default_value='',
                              description='e.g. "pluto_1 pluto_4": these drones from drones_file (router IPs, trims, marker ID = '
                                          'the number on the drone); replaces n, hosts, trims, marker_ids'),
        DeclareLaunchArgument('drones_file',
                              default_value=os.path.join(_WS_SRC, 'pluto_swarm_bridge', 'config', 'drones.yaml'),
                              description='drones.yaml for drones:="pluto_N ..." (router IP, port, trims)'),
        DeclareLaunchArgument('n', default_value='2', description='Number of drones (pluto_1 .. pluto_{n})'),
        DeclareLaunchArgument('hosts', default_value='192.168.0.101 192.168.0.102',
                              description='Space-separated Pluto IPs on the shared router, one per drone'),
        DeclareLaunchArgument('marker_ids', default_value='',
                              description='Space-separated WhyCode ID per drone; empty = pluto_N is ID N'),
        DeclareLaunchArgument('yaw_refs', default_value='',
                              description='Space-separated whycon_angle_ref (rad) per drone from whycode_yaw_calib; '
                                          'empty = each drone must start facing the image top'),
        DeclareLaunchArgument('trims', default_value='',
                              description='Space-separated "trim_roll,trim_pitch" per drone; empty = hardware.yaml'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'hardware.yaml'),
                              description='Parameter file for bridges, estimators and stabilizers'),
        DeclareLaunchArgument('pnp_calib', default_value=os.path.join(_WS_SRC, 'cam_testing', 'arena_pnp.yaml'),
                              description='PnP calibration from cam_testing arena_pnp_calibrate.py'),
        DeclareLaunchArgument('color_profile', default_value='1280,720,30',
                              description='Must match the colour profile used for the PnP calibration'),
        DeclareLaunchArgument('target_z', default_value='0.5', description='Hover height, m'),
        DeclareLaunchArgument('hold_time', default_value='15.0', description='Hover time once all are holding, s'),
        DeclareLaunchArgument('tolerance', default_value='0.15',
                              description='Hover timer starts once every drone is within this distance, m'),
        DeclareLaunchArgument('arena_offset_x', default_value='-1.295',
                              description='-dist_x/2: origin at the arena centre (2.59 m ArUco arena)'),
        DeclareLaunchArgument('arena_offset_y', default_value='-0.985',
                              description='-dist_y/2: origin at the arena centre (1.97 m ArUco arena)'),
        DeclareLaunchArgument('use_tof', default_value='false',
                              description='true: feed each downward ToF to its estimator and stabilizer'),
        DeclareLaunchArgument('impl', default_value='python',
                              description='python only (the C++ port magis_controller_cpp was removed)'),
        DeclareLaunchArgument('adaptation', default_value='false',
                              description='true: adaptive PID gains (pluto_apid_stabilizer)'),
        DeclareLaunchArgument('mission', default_value='true',
                              description='false: no swarm_hover_node, drones stay disarmed on the ground'),
        DeclareLaunchArgument('log', default_value='true', description='true: run_logger (drona_controller, LOGGING.md)'),
        DeclareLaunchArgument('log_dir', default_value='/ws/src/drona_swarm/logs/flights',
                              description='Run folder <log_dir>/hw_swarm_hover_<time>/'),
        DeclareLaunchArgument('start_delay', default_value='4.0',
                              description='s before the estimators start (camera + MSP links come up first)'),
        OpaqueFunction(function=_nodes),
    ])
