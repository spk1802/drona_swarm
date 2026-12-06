import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
from rs_common import realsense_args  # noqa: E402

ARGS = [
    ('depth_module.depth_profile', '1280,720,30'),
    ('spatial_filter.enable', 'false'),
    ('temporal_filter.enable', 'false'),
    ('initial_reset', 'true'),
]


def generate_launch_description():
    forwarded = {name: LaunchConfiguration(name) for name, _ in ARGS}
    forwarded['enable_depth'] = 'true'
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default) for name, default in ARGS]
        + [realsense_args(forwarded)])
