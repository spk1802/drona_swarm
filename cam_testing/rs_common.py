import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

STREAMS_OFF = {
    'enable_color': 'false', 'enable_depth': 'false',
    'enable_infra1': 'false', 'enable_infra2': 'false',
    'enable_gyro': 'false', 'enable_accel': 'false',
}


def realsense(**overrides):
    return realsense_args({k.replace('__', '.'): v for k, v in overrides.items()})


def realsense_args(args):
    rs_launch = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    full = {'camera_name': 'camera', 'camera_namespace': 'camera', **STREAMS_OFF, **args}
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(rs_launch), launch_arguments=full.items())
