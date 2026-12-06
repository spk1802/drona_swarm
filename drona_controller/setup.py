import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drona_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch', 'sim'), glob('launch/sim/*.launch.py')),
        (os.path.join('share', package_name, 'launch', 'hw'), glob('launch/hw/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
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
            'magis_fc_node = drona_controller.firmware.magis_fc_node:main',
            'state_estimator = drona_controller.estimation.state_estimator:main',
            'hw_state_estimator = drona_controller.estimation.hw_state_estimator:main',
            'flight_logger = drona_controller.tools.flight_logger:main',
            'run_logger = drona_controller.tools.run_logger:main',
            'flight_report = drona_controller.tools.flight_report:main',
            'pluto_stabilizer = drona_controller.control.pluto_stabilizer:main',
            'smc_stabilizer = drona_controller.control.smc_stabilizer:main',
            'mission_node = drona_controller.missions.mission_node:main',
            'swarm_hold_node = drona_controller.missions.swarm_hold_node:main',
            'swarm_guard = drona_controller.missions.swarm_guard_node:main',
            'marker_router = drona_controller.estimation.marker_router:main',
            'pluto_msp_bridge = drona_controller.comms.pluto_msp_bridge:main',
            'drone_association = drona_controller.estimation.drone_association:main',
            'swarm_formation_node = drona_controller.formation.swarm_formation_node:main',
            'vf_cbf_formation_node = drona_controller.formation.vf_cbf_formation_node:main',
            'task1_wave_node = drona_controller.formation.task1_wave_node:main',
            'task2_wave_node = drona_controller.formation.task1_wave_node:main_task2',
            'disturbance_node = drona_controller.missions.disturbance_node:main',
            'swarm_viz_node = drona_controller.tools.swarm_viz_node:main',
        ],
    },
)
