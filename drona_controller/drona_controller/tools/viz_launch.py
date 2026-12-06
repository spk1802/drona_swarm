import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

_MESH = 'world_setup/drona_models/pluto_drone/meshes/pluto.obj'


def pluto_mesh():
    for root in (os.environ.get('PLUTO_WS_SRC'), '/ws/src/drona_swarm',
                 os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), *['..'] * 3))):
        if root and os.path.isfile(os.path.join(root, _MESH)):
            return 'file://' + os.path.join(root, _MESH)
    return ''


def viz_actions(task, drones, params, camera_height=3.0, use_sim_time=True, image_topic=''):
    share = get_package_share_directory('drona_controller')
    return [
        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_overhead_cam',
             arguments=['--x', '0', '--y', '0', '--z', str(camera_height), '--roll', '3.14159265',
                        '--frame-id', 'map', '--child-frame-id', 'overhead_cam'],
             parameters=[{'use_sim_time': use_sim_time}], output='log'),
        Node(package='drona_controller', executable='swarm_viz_node', name='swarm_viz', output='log',
             parameters=[{'use_sim_time': use_sim_time, 'drones': list(drones), 'mesh': pluto_mesh(),
                          'camera_height': float(camera_height), **params}]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(share, 'rviz', f'{task}.rviz')],
             remappings=[('/overhead_cam/image', image_topic)] if image_topic else [],
             parameters=[{'use_sim_time': use_sim_time}]),
    ]
