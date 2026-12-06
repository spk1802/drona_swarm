import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.dirname(os.path.dirname(HERE)))
from rs_common import realsense  # noqa: E402


def generate_launch_description():
    params = DeclareLaunchArgument(
        'params', default_value=os.path.join(HERE, 'aruco_params.yaml'))
    profile = DeclareLaunchArgument('color_profile', default_value='1280,720,30')

    camera = realsense(enable_color='true', rgb_camera__color_profile=LaunchConfiguration('color_profile'))

    aruco = ExecuteProcess(
        cmd=['python3', os.path.join(HERE, 'aruco_detect.py'),
             '--ros-args', '--params-file', LaunchConfiguration('params')],
        output='screen', emulate_tty=True)

    return LaunchDescription([params, profile, camera, aruco])
