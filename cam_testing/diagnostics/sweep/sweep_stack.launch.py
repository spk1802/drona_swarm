import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue  # noqa: F401

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, ROOT)
from rs_common import realsense_args  # noqa: E402

DEFAULTS = {
    'stream': 'color', 'profile': '1280,720,30', 'exposure': '-1',
    'id_bits': '5', 'num_markers': '4', 'identify': 'true', 'circle_diameter': '0.08', 'min_size': '30',
}


def setup(context):
    g = {k: context.launch_configurations[k] for k in DEFAULTS}
    ir = g['stream'] == 'ir'
    exp = int(g['exposure'])
    if ir:
        a = {'enable_infra1': 'true', 'depth_module.infra_profile': g['profile'],
             'depth_module.enable_auto_exposure': 'true' if exp < 0 else 'false'}
        if exp >= 0:
            a['depth_module.exposure'] = str(exp)
        topic, info = '/camera/camera/infra1/image_rect_raw', '/camera/camera/infra1/camera_info'
    else:
        a = {'enable_color': 'true', 'rgb_camera.color_profile': g['profile'],
             'rgb_camera.enable_auto_exposure': 'true' if exp < 0 else 'false'}
        topic, info = '/camera/camera/color/image_raw', '/camera/camera/color/camera_info'
    cam = realsense_args(a)
    who = Node(
        package='whycode', executable='whycode_node', name='whycode_node', output='screen',
        parameters=[os.path.join(ROOT, 'whycon_params.yaml'), {
            'info_topic': info, 'img_base_topic': topic,
            'identify': g['identify'].lower() == 'true', 'id_bits': int(g['id_bits']),
            'num_markers': int(g['num_markers']), 'circle_diameter': float(g['circle_diameter']),
            'min_size': int(g['min_size']), 'min_size_outer': 15, 'min_size_inner': 8,
            'use_gui': False, 'draw_coords': False, 'draw_segments': False,
        }])
    return [cam, who]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULTS.items()]
                             + [OpaqueFunction(function=setup)])
