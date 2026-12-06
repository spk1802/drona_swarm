import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    default = os.path.join(get_package_share_directory("pluto_swarm_bridge"), "config", "drones.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("file", default_value=default, description="drones.yaml"),
        DeclareLaunchArgument("wait", default_value="30", description="seconds to wait per run"),
        ExecuteProcess(cmd=["ros2", "run", "pluto_swarm_bridge", "pluto_wifi_setup", "--check",
                            "--file", LaunchConfiguration("file"), "--wait", LaunchConfiguration("wait")],
                       output="screen", emulate_tty=True),
    ])
