import importlib.util
import os

import pytest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.actions import RegisterEventHandler
from launch_ros.actions import Node

SRC = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..'))
CASES = [
    ('drona_controller/launch/sim/task1_run.launch.py', {'n': '1'}),
    ('drona_controller/launch/sim/task2_run.launch.py', {'n': '4'}),
    ('drona_controller/launch/hw/hw_hold_pid.launch.py', {}),
    ('drona_controller/launch/hw/hw_single_task1.launch.py', {}),
    ('drona_controller/launch/hw/hw_single_task2.launch.py', {}),
    ('drona_controller/launch/hw/hw_swarm_hold.launch.py', {'drones': 'pluto_5 pluto_7'}),
    ('drona_controller/launch/hw/hw_swarm_task1.launch.py', {'drones': 'pluto_5 pluto_7'}),
    ('drona_controller/launch/hw/hw_swarm_task2.launch.py', {'drones': 'pluto_5 pluto_7'}),
    ('magis_ros_controller/launch/hw_hover.launch.py', {}),
    ('magis_ros_controller/launch/hw_swarm.launch.py', {}),
    ('magis_ros_controller/launch/hw_swarm_hover.launch.py', {}),
    ('magis_ros_controller/launch/sim_swarm.launch.py', {}),
]


def walk(actions, ctx, out):
    for a in actions or []:
        if isinstance(a, OpaqueFunction):
            walk(a.execute(ctx), ctx, out)
        elif isinstance(a, TimerAction):
            walk(a.actions, ctx, out)
        elif isinstance(a, GroupAction):
            walk(a.get_sub_entities(), ctx, out)
        elif isinstance(a, RegisterEventHandler):
            h = a.event_handler
            walk(getattr(h, '_OnActionEventBase__actions_on_event', None) or [], ctx, out)
        elif isinstance(a, Node):
            out.append(a)


@pytest.mark.parametrize('rel,over', CASES, ids=[c[0].split('/')[-1] for c in CASES])
def test_one_run_logger(rel, over, tmp_path):
    path = os.path.join(SRC, rel)
    if not os.path.isfile(path):
        pytest.skip('missing')
    spec = importlib.util.spec_from_file_location('lf', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    ctx = LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            d = e.default_value
            ctx.launch_configurations[e.name] = ''.join(x.perform(ctx) for x in d) if d else ''
    ctx.launch_configurations.update(over, log_dir=str(tmp_path), rviz='false', video='false', gui='false')
    nodes = []
    try:
        walk([e for e in ld.entities if not isinstance(e, DeclareLaunchArgument)], ctx, nodes)
    except (FileNotFoundError, RuntimeError) as ex:
        if 'calib' in str(ex) or 'No ' in str(ex):
            pytest.skip(f'hardware files missing: {ex}')
        raise
    exe = [n.node_executable for n in nodes]
    assert exe.count('run_logger') == 1 and 'flight_logger' not in exe
