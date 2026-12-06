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
FORMATION_ARGS = ('line_x', 'line_y', 'line_z', 'delta', 'circle_radius',
                  'wave_amplitude', 'wave_period', 'wave_cycles', 'hold_s', 'land')
CIRCLE_ARGS = ('circle_period', 'k_wave', 'ccw')
METHOD_ARGS = ('method', 'controller', 'assemble_hold_s', 'k_sigma', 'assembly', 'cbf_margin', 'cbf_gamma', 'cbf_order')
WIND_ARGS = ('wind', 'wind_ax', 'wind_ay', 'gust_drone', 'gust_ax', 'gust_ay', 'gust_t', 'gust_s')
WAVE_RAMP = 2.0


def _team_revolutions(circle_period, ccw, wave_period, wave_cycles):
    if circle_period <= 0:
        return 0.0
    turns = max(1, round((2 * WAVE_RAMP + wave_cycles * wave_period) / circle_period))
    return float(turns if ccw else -turns)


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
    flag = lambda k: arg(k).strip().lower() == 'true'  # noqa: E731
    n = int(arg('n'))
    share = get_package_share_directory('drona_controller')
    method = arg('method').strip().lower()
    if method not in ('team', 'ours'):
        raise RuntimeError(f"method must be team or ours, got '{method}'")
    controller = arg('controller').strip() or ('smc_stabilizer' if method == 'ours' else 'pluto_stabilizer')

    delta, r_arg = float(arg('delta')), float(arg('circle_radius'))
    radius = r_arg if r_arg > 0 else delta / (2 * math.sin(math.pi / max(n, 2)))
    circle_period, ccw, k_wave = float(arg('circle_period')), flag('ccw'), int(float(arg('k_wave')))
    wave_period, wave_cycles = float(arg('wave_period')), float(arg('wave_cycles'))
    revs = _team_revolutions(circle_period, ccw, wave_period, wave_cycles)
    print(f'[task2_run] method {method}, controller {controller}, circle r {radius:.3f} m, '
          + (f'ring {circle_period:g} s per lap {"CCW" if ccw else "CW"}' if circle_period > 0 else 'static ring')
          + (f' (team: {revs:+g} turn(s) during the wave)' if method == 'team' else ''))

    log, csv, run_dir = [], '', ''
    if flag('record'):
        run_dir = make_run_dir(arg('log_dir'), f'task2_{method}_{arg("assembly")}_n{n}',
                               {**{k: arg(k) for k in SWARM_ARGS + FORMATION_ARGS + CIRCLE_ARGS + METHOD_ARGS
                                   + WIND_ARGS},
                                'controller': controller, 'radius': radius,
                                'wave_revolutions': revs if method == 'team' else 0.0})
        print(f'[task2_run] logging to {run_dir}')
        log = logging_actions(run_dir)
        csv = os.path.join(run_dir, os.path.basename(run_dir) + '.csv')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim', 'sim_swarm.launch.py')),
        launch_arguments={**{k: arg(k) for k in SWARM_ARGS},
                          'auto_takeoff': 'false', 'controllers': 'true',
                          'controller': controller, 'rviz': 'false'}.items())

    drones = [f'pluto_{i + 1}' for i in range(n)]
    params = {'use_sim_time': True, 'drones': drones, 'formation': 'circle',
              'line_x': float(arg('line_x')), 'line_y': float(arg('line_y')), 'line_z': float(arg('line_z')),
              'delta': delta, 'circle_radius': r_arg,
              'wave': True, 'wave_amplitude': float(arg('wave_amplitude')),
              'wave_period': wave_period, 'wave_cycles': wave_cycles,
              'wave_wavelength': 2 * math.pi * radius / k_wave if k_wave > 1 else 0.0,
              'wave_revolutions': revs,
              'hold_s': float(arg('hold_s')), 'land': flag('land')}
    if method == 'ours':
        params.update(wave=False, land=False, hold_s=float(arg('assemble_hold_s')), wave_revolutions=0.0)
    assembly = arg('assembly').strip().lower()
    if assembly not in ('scp', 'vf_cbf'):
        raise RuntimeError(f"assembly must be scp or vf_cbf, got '{assembly}'")
    if assembly == 'vf_cbf' and method == 'team':
        raise RuntimeError('assembly:=vf_cbf only assembles the circle: use method:=ours (our wave)')
    if assembly == 'vf_cbf':
        formation = vf_cbf_node(arg, params, run_dir=run_dir)
    else:
        formation = Node(package='drona_controller', executable='swarm_formation_node',
                         name='swarm_formation', output='screen', parameters=[params])
    print(f'[task2_run] assembly {assembly}')

    extra = [formation]
    last = formation
    if flag('wind'):
        extra.append(Node(package='drona_controller', executable='disturbance_node',
                          name='disturbance', output='screen', parameters=[{
                              'use_sim_time': True, 'drones': drones,
                              'min_z': float(arg('line_z')) - 0.15,
                              'wind_ax': float(arg('wind_ax')), 'wind_ay': float(arg('wind_ay')),
                              'gust_drone': arg('gust_drone'),
                              'gust_ax': float(arg('gust_ax')), 'gust_ay': float(arg('gust_ay')),
                              'gust_t': float(arg('gust_t')), 'gust_s': float(arg('gust_s'))}]))
    if method == 'ours':
        wave = Node(package='drona_controller', executable='task2_wave_node',
                    name='task2_wave', output='screen', parameters=[{
                        'use_sim_time': True, 'drones': drones, 'formation': 'circle',
                        'line_x': float(arg('line_x')), 'line_y': float(arg('line_y')),
                        'line_z': float(arg('line_z')), 'delta': delta, 'circle_radius': r_arg,
                        'circle_period': circle_period, 'k_wave': k_wave, 'ccw': ccw,
                        'wave_amplitude': float(arg('wave_amplitude')),
                        'wave_period': wave_period, 'wave_cycles': wave_cycles,
                        'k_sigma': float(arg('k_sigma')),
                        'hold_s': float(arg('hold_s')), 'land': flag('land'),
                        'report_file': os.path.join(run_dir, 'wave_report.txt') if run_dir else ''}])
        extra.append(RegisterEventHandler(OnProcessExit(target_action=formation, on_exit=[wave])))
        last = wave
    if flag('auto_exit'):
        extra.append(RegisterEventHandler(OnProcessExit(
            target_action=last, on_exit=[TimerAction(period=float(arg('exit_delay')), actions=[
                EmitEvent(event=Shutdown(reason='task 2 finished'))])])))
    viz = []
    if flag('rviz'):
        viz = viz_actions('task2', drones, {
            'formation': 'circle', 'line_x': float(arg('line_x')), 'line_y': float(arg('line_y')),
            'line_z': float(arg('line_z')), 'delta': delta, 'circle_radius': radius,
            'wave_amplitude': float(arg('wave_amplitude')),
            'task_label': f'TASK2|{method}',
            'wave_k': float(k_wave * (1 if (ccw or method == 'team') else -1)),
            'status_topic': '/task2_wave/status' if method == 'ours' else ''})
    if run_dir:
        log = log + [run_logger(run_dir, drones, sim=True, legacy_csv=csv, report=False,
                                frame={'whycon_frame': 'camera', 'camera_height': 3.0},
                                meta=f'task2_run method={method} assembly={assembly} n={n} '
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
        D('line_x', default_value='0.0', description='circle centre x (m)'),
        D('line_y', default_value='0.0', description='circle centre y (m)'),
        D('line_z', default_value='0.9', description='circle height (m)'),
        D('delta', default_value='0.6', description='chord between neighbours (m); keep-out is ~0.51 m'),
        D('circle_radius', default_value='0.0', description='m; 0 = delta / (2 sin(pi/N))'),
        D('wave_amplitude', default_value='0.25', description='A (m)'),
        D('wave_period', default_value='6.2', description='s (team: stretched to the v/a/j limits)'),
        D('wave_cycles', default_value='3.0'),
        D('circle_period', default_value='30.0', description='s per ring lap; 0 = static ring'),
        D('k_wave', default_value='1', description='wave crests around the ring'),
        D('ccw', default_value='true', description='ring turns counter-clockwise seen from above'),
        D('hold_s', default_value='5.0', description='hold the circle before landing (s)'),
        D('land', default_value='true'),
        D('method', default_value='team', description="team | ours"),
        D('controller', default_value='',
          description="pluto_stabilizer | smc_stabilizer; empty = smc for ours, pid for team"),
        D('assemble_hold_s', default_value='2.0', description='ours: circle hold before the wave (s)'),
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
        D('exit_delay', default_value='8.0', description='s after the last node exits before shutdown'),
        D('rviz', default_value='true', description='open RViz with the swarm markers (rviz/task2.rviz); false = no RViz'),
        OpaqueFunction(function=_setup),
    ])
