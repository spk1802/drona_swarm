import os
import re
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
_WS_SRC = next((p for p in (os.environ.get('PLUTO_WS_SRC'),
                            _REPO_DIR,
                            '/ws/src/drona_swarm',
                            '/ws/src',
                            os.path.expanduser('~/pluto_ws/src/drona_swarm'),
                            os.path.expanduser('~/pluto_ws/src'))
                if p and os.path.isdir(os.path.join(p, 'world_setup'))), _REPO_DIR)

XACRO_DIR = os.path.join(_WS_SRC, 'world_setup/drona_models/pluto_drone')


def marker_id_for(ns, given=''):
    given = str(given).strip()
    if given:
        mid = int(given)
    else:
        m = re.fullmatch(r'pluto_(\d+)', ns)
        if not m:
            raise RuntimeError(f"no marker_id given and none in the name '{ns}' (expected pluto_<N>)")
        mid = int(m.group(1))
    if not 0 <= mid <= 18:
        raise RuntimeError(f'{ns}: marker_id {mid} out of range (1..18 WhyCode, 0 plain WhyCon)')
    return mid


def _spawn(context):
    ns = LaunchConfiguration('ns').perform(context)
    x = LaunchConfiguration('x').perform(context)
    y = LaunchConfiguration('y').perform(context)
    z = LaunchConfiguration('z').perform(context)
    shared = LaunchConfiguration('bridge_shared').perform(context).lower() == 'true'
    marker_id = marker_id_for(ns, LaunchConfiguration('marker_id').perform(context))

    urdf_xml = subprocess.check_output(
        ['xacro', os.path.join(XACRO_DIR, 'pluto.urdf.xacro'), f'namespace:={ns}',
         f'marker_id:={marker_id}'],
        cwd=XACRO_DIR).decode('utf-8')

    spawn = Node(
        package='ros_gz_sim', executable='create', name=f'spawn_{ns}',
        arguments=['-world', 'pluto_world', '-name', ns, '-string', urdf_xml,
                   '-x', x, '-y', y, '-z', z],
        output='screen')

    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name=f'{ns}_bridge',
        arguments=([
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/overhead_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/overhead_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ] if shared else []) + [
            f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            f'/{ns}/magnetic_field@sensor_msgs/msg/MagneticField[gz.msgs.Magnetometer',
            f'/{ns}/air_pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure',
            f'/{ns}/tof@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/{ns}/command/motor_speed@actuator_msgs/msg/Actuators]gz.msgs.Actuators',
            f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
        remappings=[(f'/{ns}/odom', f'/{ns}/ground_truth/odom')],
        output='screen')
    return [spawn, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ns', default_value='pluto_1'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.1'),
        DeclareLaunchArgument('marker_id', default_value='',
                              description="WhyCode ID 1..18; '' = number in ns; 0 = plain WhyCon"),
        DeclareLaunchArgument('bridge_shared', default_value='true',
                              description='Also bridge /clock and the overhead camera'),
        OpaqueFunction(function=_spawn),
    ])
