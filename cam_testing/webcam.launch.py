import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))


def _camera(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    over = {'color_profile': arg('color_profile'), 'require_calibration': arg('require_calibration') == 'true'}
    if arg('webcam_device'):
        over['device'] = arg('webcam_device')
    if arg('webcam_intrinsics'):
        over['camera_info_file'] = arg('webcam_intrinsics')
    return [Node(package='cam_testing', executable='webcam_camera.py', name='webcam_camera', output='screen',
                 emulate_tty=True, parameters=[arg('webcam_params'), over])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('color_profile', default_value='1280,720,60', description='W,H,fps'),
        DeclareLaunchArgument('webcam_device', default_value='',
                              description="'' = webcam_params.yaml (auto); /dev/videoN or USB id vvvv:pppp"),
        DeclareLaunchArgument('webcam_params', default_value=os.path.join(HERE, 'webcam_params.yaml')),
        DeclareLaunchArgument('webcam_intrinsics', default_value='',
                              description="'' = cam_testing/webcam_intrinsics.yaml"),
        DeclareLaunchArgument('require_calibration', default_value='false'),
        OpaqueFunction(function=_camera),
    ])
