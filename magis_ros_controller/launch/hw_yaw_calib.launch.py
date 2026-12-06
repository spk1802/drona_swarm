import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

_WS_SRC = next((p for p in ('/ws/src/drona_swarm', '/ws/src')
                if os.path.isdir(os.path.join(p, 'cam_testing'))), '/ws/src')


def generate_launch_description():
    share = get_package_share_directory('magis_ros_controller')
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': LaunchConfiguration('num_markers'),
            'color_profile': LaunchConfiguration('color_profile'),
        }.items())
    calib = Node(
        package='magis_ros_controller', executable='whycode_yaw_calib', name='whycode_yaw_calib',
        output='screen', emulate_tty=True,
        parameters=[{
            'topic': '/whycode_node/markers',
            'duration': ParameterValue(LaunchConfiguration('duration'), value_type=float),
            'out_file': LaunchConfiguration('out_file'),
            'max_spread_deg': ParameterValue(LaunchConfiguration('max_spread_deg'), value_type=float),
        }])
    return LaunchDescription([
        DeclareLaunchArgument('num_markers', default_value='1',
                              description='Markers in view (calibrate several drones at once if you like)'),
        DeclareLaunchArgument('color_profile', default_value='1280,720,30',
                              description='Colour stream WxH,fps (same as for flying)'),
        DeclareLaunchArgument('start_delay', default_value='5.0',
                              description='s before collecting, lets the camera exposure settle'),
        DeclareLaunchArgument('duration', default_value='3.0', description='Collection time, s'),
        DeclareLaunchArgument('out_file',
                              default_value=os.path.join(_WS_SRC, 'magis_ros_controller', 'config', 'marker_yaw_refs.yaml'),
                              description='Per-ID calibration file (read by state_estimator yaw_refs_file)'),
        DeclareLaunchArgument('max_spread_deg', default_value='3.0',
                              description='IDs noisier than this are not saved'),
        camera,
        TimerAction(period=LaunchConfiguration('start_delay'), actions=[calib]),
        RegisterEventHandler(OnProcessExit(
            target_action=calib, on_exit=[EmitEvent(event=Shutdown(reason='yaw calibration done'))])),
    ])
