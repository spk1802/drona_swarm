import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drona_controller.tools.run_logging import logging_actions, make_run_dir, run_logger
from drona_controller.tools.viz_launch import viz_actions

SWARM_ARGS = ('n', 'seed', 'x_range', 'y_range', 'min_separation', 'gui', 'msp_port', 'whycode_ids',
              'controller_params')
FORMATION_ARGS = ('line_x', 'line_y', 'line_z', 'line_dir', 'delta',
                  'wave', 'wave_amplitude', 'wave_period', 'wave_cycles', 'hold_s', 'land')
METHOD_ARGS = ('method', 'controller', 'assemble_hold_s', 'k_sigma', 'assembly', 'cbf_margin', 'cbf_gamma', 'cbf_order')
WIND_ARGS = ('wind', 'wind_ax', 'wind_ay', 'gust_drone', 'gust_ax', 'gust_ay', 'gust_t', 'gust_s')


def _num(v):
    try:
        return float(v)
    except ValueError:
        return v


def vf_cbf_node(arg, params, line_deg=None, run_dir=''):
    vp = {k: params[k] for k in ('use_sim_time', 'drones', 'formation', 'line_x', 'line_y', 'line_z', 'delta',
                                 'hold_s', 'land') if k in params}
    if line_deg is not None:
        vp['line_dir'] = str(line_deg)
    if 'circle_radius' in params:
        vp['circle_radius'] = float(params['circle_radius'])
    for k in ('cbf_margin', 'cbf_gamma', 'cbf_order'):
        vp[k] = int(float(arg(k))) if k == 'cbf_order' else float(arg(k))
    vp['a_max_ref'] = float(arg('vf_a_max'))
    vp['lift_through'] = arg('vf_lift_through').strip().lower() == 'true'
    vp['report_file'] = os.path.join(run_dir, 'vf_cbf_report.txt') if run_dir else ''
    return Node(package='drona_controller', executable='vf_cbf_formation_node',
                name='vf_cbf_formation', output='screen', parameters=[vp])


def _setup(context):
    arg = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    n = int(arg('n'))
    share = get_package_share_directory('drona_controller')
    method = arg('method').strip().lower()
    if method not in ('team', 'ours'):
        raise RuntimeError(f"method must be team or ours, got '{method}'")
    controller = arg('controller').strip() or ('smc_stabilizer' if method == 'ours' else 'pluto_stabilizer')
    print(f'[task1_run] method {method}, controller {controller}')

    log, csv, run_dir = [], '', ''
    if arg('record').lower() == 'true':
        run_dir = make_run_dir(arg('log_dir'), f'task1_{method}_{arg("assembly")}_n{n}',
                               {**{k: arg(k) for k in SWARM_ARGS + FORMATION_ARGS + METHOD_ARGS + WIND_ARGS},
                                'controller': controller})
        print(f'[task1_run] logging to {run_dir}')
        log = logging_actions(run_dir)
        csv = os.path.join(run_dir, os.path.basename(run_dir) + '.csv')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim', 'sim_swarm.launch.py')),
        launch_arguments={**{k: arg(k) for k in SWARM_ARGS},
                          'auto_takeoff': 'false', 'controllers': 'true',
                          'controller': controller, 'rviz': 'false'}.items())

    drones = [f'pluto_{i + 1}' for i in range(n)]
    params = {'use_sim_time': True, 'drones': drones,
              'formation': 'line', 'wave_revolutions': 0.0}
    for k in FORMATION_ARGS:
        v = arg(k)
        params[k] = (v.lower() == 'true') if v.lower() in ('true', 'false') else _num(v)
    d = arg('line_dir').strip().lower()
    line_deg = float({'x': 0.0, 'y': 90.0}.get(d, d))
    params['line_dir'] = str(line_deg)
    wave_params = dict(params)
    if method == 'ours':
        params.update(wave=False, land=False, hold_s=float(arg('assemble_hold_s')))
    assembly = arg('assembly').strip().lower()
    if assembly not in ('scp', 'vf_cbf'):
        raise RuntimeError(f"assembly must be scp or vf_cbf, got '{assembly}'")
    if assembly == 'vf_cbf' and method == 'team' and wave_params['wave']:
        raise RuntimeError('assembly:=vf_cbf only assembles the line: use method:=ours (our wave) or wave:=false')
    if assembly == 'vf_cbf':
        formation = vf_cbf_node(arg, params, line_deg, run_dir)
    else:
        formation = Node(package='drona_controller', executable='swarm_formation_node',
                         name='swarm_formation', output='screen', parameters=[params])
    print(f'[task1_run] assembly {assembly}')

    extra = [formation]
    last = formation
    if arg('wind').lower() == 'true':
        extra.append(Node(package='drona_controller', executable='disturbance_node',
                          name='disturbance', output='screen', parameters=[{
                              'use_sim_time': True, 'drones': drones,
                              'min_z': float(arg('line_z')) - 0.15,
                              'wind_ax': float(arg('wind_ax')), 'wind_ay': float(arg('wind_ay')),
                              'gust_drone': arg('gust_drone'),
                              'gust_ax': float(arg('gust_ax')), 'gust_ay': float(arg('gust_ay')),
                              'gust_t': float(arg('gust_t')), 'gust_s': float(arg('gust_s'))}]))
    if method == 'ours':
        wave = Node(package='drona_controller', executable='task1_wave_node',
                    name='task1_wave', output='screen', parameters=[{
                        'use_sim_time': True, 'drones': drones,
                        'line_x': float(wave_params['line_x']), 'line_y': float(wave_params['line_y']),
                        'line_z': float(wave_params['line_z']), 'line_dir': line_deg,
                        'delta': float(wave_params['delta']),
                        'wave_amplitude': float(wave_params['wave_amplitude']),
                        'wave_period': float(wave_params['wave_period']),
                        'wave_cycles': float(wave_params['wave_cycles']),
                        'k_sigma': float(arg('k_sigma')),
                        'hold_s': float(wave_params['hold_s']), 'land': bool(wave_params['land']),
                        'report_file': os.path.join(run_dir, 'wave_report.txt') if run_dir else ''}])
        extra.append(RegisterEventHandler(OnProcessExit(target_action=formation, on_exit=[wave])))
        last = wave
    if arg('auto_exit').lower() == 'true':
        extra.append(RegisterEventHandler(OnProcessExit(
            target_action=last, on_exit=[TimerAction(period=float(arg('exit_delay')), actions=[
                EmitEvent(event=Shutdown(reason='task 1 finished'))])])))
    viz = []
    if arg('rviz').lower() == 'true':
        viz = viz_actions('task1', drones, {
            'formation': 'line', 'line_x': float(params['line_x']), 'line_y': float(params['line_y']),
            'line_z': float(params['line_z']), 'line_dir': line_deg, 'delta': float(params['delta']),
            'wave_amplitude': float(params['wave_amplitude']) if wave_params['wave'] else 0.0,
            'task_label': f'TASK1|{method}',
            'wave_k': ((math.pi / 2 if method == 'ours' else 2 * math.pi / n) / float(params['delta'])
                       if wave_params['wave'] else 0.0),
            'status_topic': '/task1_wave/status' if method == 'ours' else ''})
    if run_dir:
        log = log + [run_logger(run_dir, drones, sim=True, legacy_csv=csv, report=False,
                                frame={'whycon_frame': 'camera', 'camera_height': 3.0},
                                meta=f'task1_run method={method} assembly={assembly} n={n} '
                                     f'controller={controller}')]
    return log + [sim] + viz + [TimerAction(period=5.0 + n + 4.0, actions=extra)]


def generate_launch_description():
    D = DeclareLaunchArgument
    return LaunchDescription([
        D('n', default_value='4'),
        D('seed', default_value='7', description='spawn layout, -1 = random each run'),
        D('x_range', default_value='0.5'),
        D('y_range', default_value='1.0'),
        D('min_separation', default_value='0.5'),
        D('gui', default_value='true'),
        D('msp_port', default_value='2323'),
        D('controller_params', default_value='',
          description="params file for every drone's stabilizer, e.g. /ws/src/drona_swarm/drona_controller/config/hardware.yaml (hardware gains / take-off / guards in Gazebo); the per-drone values (target, sim time) still win. '' = node defaults"),
        D('whycode_ids', default_value='true',
          description='true: WhyCode ID i on pluto_i, routed by ID; false: plain WhyCon + drone_association'),
        D('line_x', default_value='0.0'),
        D('line_y', default_value='0.0'),
        D('line_z', default_value='0.9', description='line height (m)'),
        D('line_dir', default_value='y', description="'x', 'y' or degrees from +x (long side of the view is y)"),
        D('delta', default_value='0.6', description='gap between neighbours (m); keep-out is ~0.51 m'),
        D('wave', default_value='true'),
        D('wave_amplitude', default_value='0.25', description='A (m)'),
        D('wave_period', default_value='4.0', description='minimum period (s); stretched to the v/a/j limits'),
        D('wave_cycles', default_value='3.0'),
        D('hold_s', default_value='5.0', description='hold the line before landing (s)'),
        D('land', default_value='true'),
        D('method', default_value='team', description="team | ours"),
        D('controller', default_value='',
          description="pluto_stabilizer | smc_stabilizer; empty = smc for ours, pid for team"),
        D('assemble_hold_s', default_value='2.0', description='ours: line hold before the wave (s)'),
        D('k_sigma', default_value='2.0', description='ours: leader clock slow-down per m of error'),
        D('wind', default_value='false'),
        D('wind_ax', default_value='0.3'), D('wind_ay', default_value='0.0'),
        D('gust_drone', default_value='pluto_1'),
        D('gust_ax', default_value='0.8'), D('gust_ay', default_value='0.0'),
        D('gust_t', default_value='8.0', description='s after the wind starts'),
        D('gust_s', default_value='3.0'),
        D('assembly', default_value='scp', description='scp | vf_cbf (take-off to the formation)'),
        D('cbf_margin', default_value='0.12', description='vf_cbf: keep-out = 2 R_phys + margin (m)'),
        D('cbf_gamma', default_value='3.0', description='vf_cbf: CBF rate (1/s)'),
        D('cbf_order', default_value='1', description='vf_cbf: 1 velocity CBF, 2 acceleration-level CBF'),
        D('vf_a_max', default_value='0.6', description='vf_cbf: rate limit on the desired velocity (m/s^2, 0 off)'),
        D('vf_lift_through', default_value='true', description='vf_cbf: climb on through lift_z (no stop)'),
        D('record', default_value='true'),
        D('log_dir', default_value='/ws/src/drona_swarm/logs'),
        D('auto_exit', default_value='true'),
        D('exit_delay', default_value='8.0', description='s after the planner exits before shutdown'),
        D('rviz', default_value='true', description='open RViz with the swarm markers (rviz/task1.rviz); false = no RViz'),
        OpaqueFunction(function=_setup),
    ])
