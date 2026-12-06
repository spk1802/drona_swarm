from setuptools import find_packages, setup

package_name = 'pluto_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pluto-swarm-26',
    maintainer_email='353780892+pluto-swarm-26@users.noreply.github.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pluto_stabilizer = pluto_control.pluto_stabilizer:main',
            'pluto_state_estimator = pluto_control.state_estimator:main',
        ],
    },
)
