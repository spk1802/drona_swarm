import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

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


def _impl_package(impl):
    impl = impl.lower()
    if impl != 'python':
        raise ValueError(f"impl:={impl}? only impl:=python: magis_controller_cpp (the C++ port) was removed from this repo")
    return 'magis_ros_controller'


def _setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    ns = arg('ns')
    use_bridge = arg('use_msp_bridge').lower() == 'true'
    share = get_package_share_directory('magis_ros_controller')
    impl_pkg = _impl_package(arg('impl'))

    gz_cmd = ['gz', 'sim', '-r', WORLD]
    if arg('gui').lower() != 'true':
        gz_cmd = ['gz', 'sim', '-s', '-r', '--headless-rendering', WORLD]
    gazebo = ExecuteProcess(
        cmd=gz_cmd, output='screen',
        additional_env={'GZ_SIM_RESOURCE_PATH':
                        MODELS + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
                        'GZ_IP': os.environ.get('GZ_IP', '127.0.0.1'),
                        'IGN_IP': os.environ.get('IGN_IP', '127.0.0.1')})

    spawn = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'spawn_pluto.launch.py')),
        launch_arguments={'ns': ns, 'x': arg('x'), 'y': arg('y'), 'z': arg('z')}.items())

    fc = Node(
        package=impl_pkg, executable='magis_fc_node',
        name=f'magis_fc_{ns}', output='screen',
        parameters=[{
            'use_sim_time': True,
            'drone_ns': ns,
            'enable_msp_server': True,
            'msp_port': int(arg('msp_port')),
            'use_ros_rc': not use_bridge,
        }])

    actions = [gazebo, TimerAction(period=5.0, actions=[spawn, fc])]

    if use_bridge:
        actions.append(TimerAction(period=7.0, actions=[Node(
            package=impl_pkg, executable='pluto_msp_bridge',
            name=f'msp_bridge_{ns}', output='screen',
            parameters=[os.path.join(share, 'config', 'sim_msp.yaml'),
                        {'drone_ns': ns, 'port': int(arg('msp_port'))}])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value='pluto_1'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.1'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('msp_port', default_value='2323'),
        DeclareLaunchArgument('use_msp_bridge', default_value='false',
                              description='Also start pluto_msp_bridge (hardware-identical path)'),
        DeclareLaunchArgument('impl', default_value='python',
                              description='python only (the C++ port magis_controller_cpp was removed)'),
        OpaqueFunction(function=_setup),
    ])
