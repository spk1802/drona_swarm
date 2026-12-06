import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _realsense():
    rs_launch = os.path.join(get_package_share_directory('realsense2_camera'),
                             'launch', 'rs_launch.py')
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments={
            'camera_name': 'camera', 'camera_namespace': 'camera',
            'enable_color': 'true', 'enable_depth': LaunchConfiguration('depth'),
            'align_depth.enable': LaunchConfiguration('depth'),
            'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
            'enable_infra1': 'false', 'enable_infra2': 'false',
            'enable_gyro': 'false', 'enable_accel': 'false',
            'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
        }.items())


def _webcam(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if arg('depth').lower() == 'true':
        print('[hw_whycode] camera:=webcam has no depth stream: depth:=true ignored (video records colour only)')
    cam_testing = get_package_share_directory('cam_testing')
    over = {'color_profile': arg('color_profile'), 'require_calibration': True}
    if arg('webcam_device'):
        over['device'] = arg('webcam_device')
    if arg('webcam_intrinsics'):
        over['camera_info_file'] = arg('webcam_intrinsics')
    params = arg('webcam_params') or os.path.join(cam_testing, 'webcam_params.yaml')
    return Node(package='cam_testing', executable='webcam_camera.py', name='webcam_camera',
                output='screen', emulate_tty=True, parameters=[params, over])


def _camera(context):
    camera = LaunchConfiguration('camera').perform(context)
    if camera not in ('webcam', 'realsense'):
        raise RuntimeError(f'camera:={camera}? use camera:=webcam (default) or camera:=realsense')
    return [_webcam(context) if camera == 'webcam' else _realsense()]


def generate_launch_description():
    params = os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml')
    whycode = Node(
        package='whycode', executable='whycode_node', name='whycode_node',
        output='screen', emulate_tty=True,
        parameters=[LaunchConfiguration('params'), {
            'num_markers': ParameterValue(LaunchConfiguration('num_markers'), value_type=int),
            'calib_file': LaunchConfiguration('calib'),
            'coords_method': ParameterValue(
                PythonExpression(["2 if '", LaunchConfiguration('calib'), "' else 0"]),
                value_type=int)}])
    return LaunchDescription([
        DeclareLaunchArgument('camera', default_value='webcam',
                              description='video source: webcam (cam_testing/WEBCAM.md) | realsense'),
        DeclareLaunchArgument('webcam_device', default_value='',
                              description="webcam: '' = webcam_params.yaml (auto), /dev/videoN or USB id"),
        DeclareLaunchArgument('webcam_params', default_value='',
                              description="webcam: parameter file ('' = cam_testing/webcam_params.yaml)"),
        DeclareLaunchArgument('webcam_intrinsics', default_value='',
                              description="webcam: checkerboard result ('' = cam_testing/webcam_intrinsics.yaml)"),
        DeclareLaunchArgument('params', default_value=params,
                              description='WhyCode parameter file'),
        DeclareLaunchArgument('color_profile', default_value='1280,720,60',
                              description='WxH,fps of the colour stream. Sweep: 848,480,60 and '
                                          '640,480,60 (~22 ms) pass; 1280,720,30 (~45 ms) '
                                          'gives 1.5x more pixels per marker'),
        DeclareLaunchArgument('depth', default_value='false',
                              description='true: also stream depth aligned to colour (for recording)'),
        DeclareLaunchArgument('depth_profile', default_value='848,480,30',
                              description='WxH,fps of the depth stream (depth:=true); same fps as colour'),
        DeclareLaunchArgument('num_markers', default_value='1',
                              description='Markers in view (1 drone test, 4 for the swarm)'),
        DeclareLaunchArgument('calib', default_value='',
                              description='Arena calibration yaml from cam_testing '
                                          'arena_calibrate.sh (empty = camera-centric)'),
        OpaqueFunction(function=_camera), whycode,
    ])
