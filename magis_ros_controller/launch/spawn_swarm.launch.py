import os
import subprocess
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

os.environ.setdefault('GZ_IP', '127.0.0.1')
os.environ.setdefault('IGN_IP', '127.0.0.1')
_REPO_DIR = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
_WS_SRC = next((p for p in (os.environ.get('PLUTO_WS_SRC'),
                            _REPO_DIR,
                            '/ws/src/drona_swarm',
                            '/ws/src',
                            os.path.expanduser('~/pluto_ws/src/drona_swarm'),
                            os.path.expanduser('~/pluto_ws/src'))
                if p and os.path.isdir(os.path.join(p, 'world_setup'))), _REPO_DIR)


def generate_launch_description():
    xacro_dir = os.path.join(_WS_SRC, 'world_setup/drona_models/pluto_drone')
    xacro_file = os.path.join(xacro_dir, 'pluto.urdf.xacro')

    spawn_poses = [
        ('pluto_1',  0.0,  0.0, 0.1),
    ]

    world_file = os.path.join(_WS_SRC, 'world_setup/pluto_world.sdf')
    models_dir = os.path.join(_WS_SRC, 'world_setup/drona_models')

    nodes = [
        DeclareLaunchArgument(
            'start_gazebo', default_value='false',
            description='Also start Gazebo with pluto_world.sdf'),
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', world_file],
            additional_env={'GZ_SIM_RESOURCE_PATH': models_dir + ':' +
                            os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
                            'GZ_IP': os.environ.get('GZ_IP', '127.0.0.1'),
                            'IGN_IP': os.environ.get('IGN_IP', '127.0.0.1')},
            condition=IfCondition(LaunchConfiguration('start_gazebo')),
            output='screen'),
    ]

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/overhead_cam/image@sensor_msgs/msg/Image[gz.msgs.Image',
        '/overhead_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
    ]

    for i, (ns, x, y, z) in enumerate(spawn_poses):
        urdf_xml = subprocess.check_output(
            ['xacro', xacro_file, f'namespace:={ns}'],
            cwd=xacro_dir
        ).decode('utf-8')

        nodes.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                name=f'spawn_{ns}',
                arguments=[
                    '-world', 'pluto_world',
                    '-name', ns,
                    '-string', urdf_xml,
                    '-x', str(x),
                    '-y', str(y),
                    '-z', str(z),
                ],
                output='screen'
            )
        )

        bridge_args.extend([
            f'/{ns}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            f'/{ns}/magnetic_field@sensor_msgs/msg/MagneticField[gz.msgs.Magnetometer',
            f'/{ns}/air_pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure',
            f'/{ns}/tof@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/{ns}/command/motor_speed@actuator_msgs/msg/Actuators]gz.msgs.Actuators',
        ])

        nodes.append(
            Node(
                package='magis_ros_controller',
                executable='magis_fc_node',
                name=f'magis_fc_node_{i}',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'drone_ns': ns,
                    'enable_msp_server': True,
                    'msp_port': 2320 + i,
                }]
            )
        )

        nodes.append(
            Node(
                package='magis_ros_controller',
                executable='state_estimator',
                name=f'state_estimator_{i}',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'drone_ns': ns,
                    'init_x': float(x),
                    'init_y': float(y),
                    'init_z': 0.025,
                    'use_rgbd': False,
                    'use_whycon': True,
                }]
            )
        )

        nodes.append(
            Node(
                package='magis_ros_controller',
                executable='pluto_stabilizer',
                name=f'pluto_stabilizer_{i}',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'drone_ns': ns,
                    'target_x': float(x),
                    'target_y': float(y),
                    'target_z': 0.80,
                }]
            )
        )

    nodes.append(
        Node(
            package='whycode',
            executable='whycode_node',
            name='whycode_node',
            output='screen',
            parameters=[
                os.path.join(get_package_share_directory('whycode'), 'config', 'default.yaml'),
                {'use_sim_time': True, 'num_markers': len(spawn_poses), 'use_gui': True},
            ],
        )
    )

    nodes.append(
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='swarm_parameter_bridge',
            arguments=bridge_args,
            output='screen'
        )
    )

    return LaunchDescription(nodes)
