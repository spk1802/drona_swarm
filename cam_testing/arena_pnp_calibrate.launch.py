import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _actions(context):
    method = LaunchConfiguration('method').perform(context)
    if method not in ('aruco', 'whycode'):
        raise ValueError(f"method must be 'aruco' or 'whycode', got '{method}'")
    profile = LaunchConfiguration('color_profile').perform(context)
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('magis_ros_controller'), 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': '5' if method == 'whycode' else '1', 'color_profile': profile,
            'params': os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml'),
        }.items())
    cmd = ['ros2', 'run', 'cam_testing', 'arena_pnp_calibrate.py', '--method', method,
           '--seconds', LaunchConfiguration('seconds').perform(context)]
    scale = LaunchConfiguration('range_scale').perform(context)
    if method == 'aruco' and scale:
        cmd += ['--range-scale', scale]
    calib = ExecuteProcess(cmd=cmd, output='screen', emulate_tty=True)
    return [camera, TimerAction(period=float(LaunchConfiguration('start_delay').perform(context)),
                                actions=[calib])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='aruco', description='aruco | whycode floor markers'),
        DeclareLaunchArgument('color_profile', default_value='1280,720,60',
                              description='WxH,fps; fly with the same profile'),
        DeclareLaunchArgument('seconds', default_value='5.0', description='collection time, s'),
        DeclareLaunchArgument('range_scale', default_value='',
                              description='aruco only: WhyCon range scale to store (default 1.0)'),
        DeclareLaunchArgument('start_delay', default_value='6.0',
                              description='s for the camera (and WhyCode) to start before collecting'),
        OpaqueFunction(function=_actions),
    ])
