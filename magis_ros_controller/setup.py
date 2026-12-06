import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'magis_ros_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'drones'), glob('config/drones/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pluto-swarm-26',
    maintainer_email='353780892+pluto-swarm-26@users.noreply.github.com',
    description='MagisV2 Firmware Emulator and Swarm Controller for Pluto 1.2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'magis_fc_node = magis_ros_controller.magis_fc_node:main',
            'state_estimator = magis_ros_controller.state_estimator:main',
            'pluto_stabilizer = magis_ros_controller.pluto_stabilizer:main',
            'pluto_apid_stabilizer = magis_ros_controller.pluto_apid_stabilizer:main',
            'outer_loop_node = magis_ros_controller.outer_loop_node:main',
            'mission_node = magis_ros_controller.mission_node:main',
            'pluto_msp_bridge = magis_ros_controller.pluto_msp_bridge:main',
            'estimator_monitor = magis_ros_controller.estimator_monitor:main',
            'drone_association = magis_ros_controller.drone_association:main',
            'crossing_test_node = magis_ros_controller.crossing_test_node:main',
            'swarm_formation_node = magis_ros_controller.swarm_formation_node:main',
            'flight_logger = magis_ros_controller.flight_logger:main',
            'flight_report = magis_ros_controller.flight_report:main',
            'marker_id_router = magis_ros_controller.marker_id_router:main',
            'swarm_hover_node = magis_ros_controller.swarm_hover_node:main',
            'whycode_yaw_calib = magis_ros_controller.whycode_yaw_calib:main',
            'swarm_sync_node = magis_ros_controller.swarm_sync_node:main',
        ],
    },
)
