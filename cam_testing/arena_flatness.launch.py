import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from rs_common import realsense_args  # noqa: E402


def _actions(context):
    def arg(n):
        return LaunchConfiguration(n).perform(context)
    camera = realsense_args({
        'enable_color': 'true', 'enable_depth': 'true', 'align_depth.enable': 'true',
        'rgb_camera.color_profile': arg('color_profile'),
        'depth_module.depth_profile': arg('depth_profile'),
        'spatial_filter.enable': arg('spatial_filter'),
        'temporal_filter.enable': 'false',
    })
    cmd = ['ros2', 'run', 'cam_testing', 'arena_flatness.py', '--seconds', arg('seconds'), '--cell', arg('cell')]
    return [camera, TimerAction(period=float(arg('start_delay')),
                                actions=[ExecuteProcess(cmd=cmd, output='screen', emulate_tty=True)])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('color_profile', default_value='1280,720,30'),
        DeclareLaunchArgument('depth_profile', default_value='1280,720,30',
                              description='D435 depth is most accurate at its highest resolution'),
        DeclareLaunchArgument('seconds', default_value='10.0', description='averaging time, s'),
        DeclareLaunchArgument('cell', default_value='0.03', description='heatmap cell size, m'),
        DeclareLaunchArgument('spatial_filter', default_value='false',
                              description='true: RealSense edge-preserving smoothing (hides small bumps)'),
        DeclareLaunchArgument('start_delay', default_value='6.0', description='s for the camera to start'),
        OpaqueFunction(function=_actions),
    ])
