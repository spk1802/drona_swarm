import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from rs_common import realsense_args  # noqa: E402

ARGS = {
    'fps': ('10', 'frames per second to record (1-30)'),
    'duration': ('0', 's, 0 = until Ctrl+C'),
    'out_dir': ('', 'empty = logs/recordings/rs_<time>'),
    'color_profile': ('1280,720,30', 'WxH,fps colour (the flight / PnP calibration profile)'),
    'depth_profile': ('848,480,30', 'WxH,fps depth; keep the fps equal to the colour fps'),
    'crf': ('23', 'H.264 quality of color.mp4: 18 near-lossless .. 28 small'),
}


def _setup(context):
    def arg(k):
        return LaunchConfiguration(k).perform(context)

    camera = realsense_args({'enable_color': 'true', 'enable_depth': 'true', 'align_depth.enable': 'true',
                             'rgb_camera.color_profile': arg('color_profile'),
                             'depth_module.depth_profile': arg('depth_profile')})
    rec = ['--fps', arg('fps'), '--duration', arg('duration'), '--crf', arg('crf')]
    if arg('out_dir'):
        rec += ['--out-dir', arg('out_dir')]
    recorder = Node(package='cam_testing', executable='realsense_recorder.py', name='realsense_recorder',
                    output='screen', emulate_tty=True, arguments=rec)
    return [camera, recorder]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d)
                              for k, (v, d) in ARGS.items()] + [OpaqueFunction(function=_setup)])
