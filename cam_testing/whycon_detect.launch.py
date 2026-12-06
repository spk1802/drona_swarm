import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
from rs_common import realsense  # noqa: E402


def generate_launch_description():
    params = DeclareLaunchArgument(
        'params', default_value=os.path.join(HERE, 'whycon_params.yaml'),
        description='WhyCode parameter file')
    profile = DeclareLaunchArgument(
        'color_profile', default_value='1280,720,60', description='WxH,fps of colour stream')


    calib = DeclareLaunchArgument(
        'calib', default_value='',
        description='Saved arena calibration yaml (empty = camera-centric coordinates)')
    coords = PythonExpression(["2 if '", LaunchConfiguration('calib'), "' else 0"])

    source = DeclareLaunchArgument('camera', default_value='webcam', description='webcam (default) | realsense (WEBCAM.md)')

    def pick_camera(context):
        name = LaunchConfiguration('camera').perform(context)
        if name == 'realsense':
            return [realsense(enable_color='true', rgb_camera__color_profile=LaunchConfiguration('color_profile'))]
        if name != 'webcam':
            raise RuntimeError(f'camera:={name}? use camera:=realsense or camera:=webcam')
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(HERE, 'webcam.launch.py')))]
    camera = OpaqueFunction(function=pick_camera)

    whycode = Node(
        package='whycode', executable='whycode_node', name='whycode_node',
        output='screen', emulate_tty=True,
        parameters=[LaunchConfiguration('params'), {
            'calib_file': LaunchConfiguration('calib'),
            'coords_method': ParameterValue(coords, value_type=int),
        }])

    return LaunchDescription([source, params, profile, calib, camera, whycode])
