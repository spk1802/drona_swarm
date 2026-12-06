import os
import random

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

os.environ.setdefault('GZ_IP', '127.0.0.1')
os.environ.setdefault('IGN_IP', '127.0.0.1')
_REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
_WS_SRC = next((p for p in (os.environ.get('PLUTO_WS_SRC'),
                            _REPO_DIR,
                            '/ws/src/drona_swarm',
                            '/ws/src',
                            os.path.expanduser('~/pluto_ws/src/drona_swarm'),
                            os.path.expanduser('~/pluto_ws/src'))
                if p and os.path.isdir(os.path.join(p, 'world_setup'))), _REPO_DIR)

WORLD = os.path.join(_WS_SRC, 'world_setup/pluto_world.sdf')
MODELS = os.path.join(_WS_SRC, 'world_setup/drona_models')


def random_positions(n, x_range, y_range, min_sep, rng, tries=20000):
    for _ in range(tries):
        pts = []
        for _ in range(n):
            for _ in range(500):
                x = rng.uniform(-x_range, x_range)
                y = rng.uniform(-y_range, y_range)
                if all((x - px) ** 2 + (y - py) ** 2 >= min_sep ** 2 for px, py in pts):
                    pts.append((round(x, 2), round(y, 2)))
                    break
            else:
                break
        if len(pts) == n:
            return pts
    raise RuntimeError(f'Cannot place {n} drones {min_sep} m apart in '
                       f'+-{x_range} x +-{y_range} m; lower min_separation or n')


def _run_logger(context, name, drones, **kw):
    try:
        from drona_controller.tools.run_logging import launch_run_logger
    except ImportError:
        print(f'[{name}] drona_controller is not installed: no run_logger')
        return []
    return launch_run_logger(context, name, drones, **kw)


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    n = int(arg('n'))
    if n > 18:
        raise ValueError(f'n={n}: only 18 WhyCode markers (IDs 1..18) exist')
    seed = int(arg('seed'))
    gui = arg('gui').lower() == 'true'
    controllers = arg('controllers').lower() == 'true'
    target_z = float(arg('target_z'))
    auto_takeoff = arg('auto_takeoff').lower() == 'true'
    adaptation = arg('adaptation').lower() == 'true'
    apid_law = arg('apid_law')
    share = get_package_share_directory('magis_ros_controller')
    impl = arg('impl').lower()
    if impl != 'python':
        raise ValueError(f"impl:={impl}? only impl:=python: magis_controller_cpp (the C++ port) was removed from this repo")
    pkg = 'magis_ros_controller'
    rng = random.Random(None if seed < 0 else seed)
    positions = random_positions(n, float(arg('x_range')), float(arg('y_range')),
                                 float(arg('min_separation')), rng)
    namespaces = [f'pluto_{i + 1}' for i in range(n)]

    gz_cmd = ['gz', 'sim', '-r', WORLD] if gui else \
        ['gz', 'sim', '-s', '-r', '--headless-rendering', WORLD]
    actions = [
        LogInfo(msg='Swarm spawn positions: ' + ', '.join(
            f'{ns}=({x:+.2f}, {y:+.2f})' for ns, (x, y) in zip(namespaces, positions))),
        ExecuteProcess(cmd=gz_cmd, output='screen', additional_env={
            'GZ_SIM_RESOURCE_PATH': MODELS + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
            'GZ_IP': os.environ.get('GZ_IP', '127.0.0.1'),
            'IGN_IP': os.environ.get('IGN_IP', '127.0.0.1')}),
    ]

    for i, (ns, (x, y)) in enumerate(zip(namespaces, positions)):
        spawn = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'spawn_pluto.launch.py')),
            launch_arguments={'ns': ns, 'x': str(x), 'y': str(y), 'z': '0.1',
                              'marker_id': str(i + 1),
                              'bridge_shared': 'true' if i == 0 else 'false'}.items())
        fc = Node(
            package=pkg, executable='magis_fc_node',
            name=f'magis_fc_{ns}', output='screen',
            parameters=[{'use_sim_time': True, 'drone_ns': ns, 'enable_msp_server': True,
                         'msp_port': int(arg('msp_port')) + i, 'use_ros_rc': True}])
        actions.append(TimerAction(period=5.0 + i, actions=[spawn, fc]))

    if not controllers:
        return actions

    whycode_cfg = os.path.join(get_package_share_directory('whycode'), 'config', 'default.yaml')
    t_ctrl = 5.0 + n + 3.0
    perception = [
        Node(package='whycode', executable='whycode_node', name='whycode_node', output='screen',
             parameters=[whycode_cfg, {'use_sim_time': True, 'num_markers': max(n, 1),
                                       'use_gui': gui}]),
        Node(package=pkg, executable='drone_association',
             name='drone_association', output='screen',
             parameters=[{'use_sim_time': True, 'drone_namespaces': namespaces}]),
    ]
    per_drone = []
    for ns, (x, y) in zip(namespaces, positions):
        per_drone += [
            Node(package=pkg, executable='state_estimator',
                 name=f'state_estimator_{ns}', output='screen',
                 parameters=[{'use_sim_time': True, 'drone_ns': ns,
                              'init_x': x, 'init_y': y,
                              'whycon_topic': f'/{ns}/whycon/markers',
                              'use_rgbd': False}]),
            Node(package=pkg,
                 executable='pluto_apid_stabilizer' if adaptation else 'pluto_stabilizer',
                 name=f'pluto_stabilizer_{ns}', output='screen',
                 parameters=[{'use_sim_time': True, 'drone_ns': ns,
                              'target_x': x, 'target_y': y, 'target_z': target_z,
                              'auto_takeoff': auto_takeoff,
                              **({'apid_law': apid_law} if adaptation else {})}]),
        ]
    actions.append(TimerAction(period=t_ctrl, actions=perception + per_drone + _run_logger(
        context, 'magis_sim_swarm', namespaces, sim=True, frame={'whycon_frame': 'camera', 'camera_height': 3.0},
        meta=f'magis sim_swarm n={n} adaptation={adaptation}')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('n', default_value='4', description='Number of drones'),
        DeclareLaunchArgument('log', default_value='true', description='true: run_logger (drona_controller, LOGGING.md)'),
        DeclareLaunchArgument('log_dir', default_value='/ws/src/drona_swarm/logs',
                              description='Run folder <log_dir>/magis_sim_swarm_<time>/'),
        DeclareLaunchArgument('seed', default_value='-1',
                              description='Random seed for spawn positions (-1 = random)'),
        DeclareLaunchArgument('x_range', default_value='0.5'),
        DeclareLaunchArgument('y_range', default_value='1.0'),
        DeclareLaunchArgument('min_separation', default_value='0.5'),
        DeclareLaunchArgument('target_z', default_value='0.8'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('msp_port', default_value='2323',
                              description='MSP port of pluto_1; pluto_N uses msp_port + N - 1'),
        DeclareLaunchArgument('auto_takeoff', default_value='true',
                              description='false: drones wait on the ground for a planner '
                                          '(swarm_formation_node)'),
        DeclareLaunchArgument('impl', default_value='python',
                              description='python only (the C++ port magis_controller_cpp was removed)'),
        DeclareLaunchArgument('adaptation', default_value='false',
                              description='true: adaptive PID outer loop '
                                          '(pluto_apid_stabilizer, gains on /<ns>/apid_gains); '
                                          'false: fixed-gain pluto_stabilizer'),
        DeclareLaunchArgument('apid_law', default_value='corrected',
                              description="with adaptation:=true: 'corrected' (gains rise "
                                          "under persistent error) or 'original' (source APID "
                                          'signs, lowers gains)'),
        DeclareLaunchArgument('controllers', default_value='true',
                              description='Also start WhyCode, association, estimators, '
                                          'stabilizers'),
        OpaqueFunction(function=_setup),
    ])
