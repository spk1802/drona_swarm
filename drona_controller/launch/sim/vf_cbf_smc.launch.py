import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _include(context):
    task = LaunchConfiguration('task').perform(context).strip()
    if task not in ('1', '2'):
        raise RuntimeError(f"task must be 1 or 2, got '{task}'")
    path = os.path.join(get_package_share_directory('drona_controller'), 'launch', 'sim',
                        f'task{task}_run.launch.py')
    args = {'method': 'ours', 'assembly': 'vf_cbf'}
    if task == '1' and 'wave_period' not in context.launch_configurations:
        args['wave_period'] = '6.2'
    print(f'[vf_cbf_smc] task {task}: SMC + VF/CBF + virtual-leader wave')
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                     launch_arguments=args.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='1', description='1 = line, 2 = ring'),
        OpaqueFunction(function=_include),
    ])
