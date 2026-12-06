import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drona_controller.tools.run_logging import (VIDEO_ARGS, camera_depth_args, camera_hfov, make_run_dir, run_logger,
                                                video_recorder)

from drona_controller.tools.viz_launch import viz_actions

HFOV = camera_hfov()
SRC = '/ws/src/drona_swarm'
LF = 'magis_ros_controller'


def bag_topics(ns):
    return ['/whycode_node/markers', '/whycode_node/markers_arena',
            f'/{ns}/state_estimate', f'/{ns}/state_estimate/vision_ok', f'/{ns}/imu',
            f'/{ns}/magis_attitude_deg', f'/{ns}/rc_command', f'/{ns}/flight_mode', f'/{ns}/setpoint',
            f'/{ns}/outer_loop_debug',
            f'/{ns}/tof']


def _drone(arg):
    d = arg('drone') or 'pluto_1'
    name = d
    if not re.fullmatch(r'pluto_[1-8]', name):
        raise RuntimeError(f'drone:={name!r}: use the full name pluto_1 .. pluto_8 (as in drones.yaml)')
    path = arg('drones_file')
    if not os.path.isfile(path):
        if arg('host'):
            return name, arg('host'), int(arg('port') or 23), None, {}
        raise RuntimeError(f'drone:={d} needs {path} (or give host:=<ip> instead)')
    drones = (yaml.safe_load(open(path)) or {}).get('drones') or []
    by_name = {str(x.get('name')): x for x in drones}
    if name not in by_name:
        raise RuntimeError(f"drone:={d} is not in {path} (have {', '.join(by_name)})")
    e = by_name[name]
    host = arg('host') or str(e.get('ip') or '')
    if not host:
        raise RuntimeError(f'{name} has no ip in {path}: run pluto_wifi_setup.py --check --write-ips')
    trims = (int(e.get('trim_roll', 0)), int(e.get('trim_pitch', 0)))
    offsets = {k: float(e[k]) for k in ('rc_roll_offset', 'rc_pitch_offset') if e.get(k) is not None}
    return name, host, int(arg('port') or e.get('port', 23)), trims, offsets


def _setup(context):
    arg = lambda k: LaunchConfiguration(k).perform(context).strip()  # noqa: E731
    flag = lambda k: arg(k).lower() == 'true'  # noqa: E731
    share = get_package_share_directory('drona_controller')
    lf_share = get_package_share_directory(LF)
    params = arg('params') or os.path.join(share, 'config', 'hardware_hold.yaml')
    ours = arg('estimator') == 'drona'
    if arg('estimator') not in ('line_formation', 'drona'):
        raise RuntimeError(f"estimator:= line_formation or drona, got {arg('estimator')!r}")
    lf_params = params if ours else (arg('lf_params') or os.path.join(lf_share, 'config', 'hardware.yaml'))
    drone, host, port, trims, offsets = _drone(arg)
    NS = drone

    w, h, _fps = (int(v) for v in arg('color_profile').split(','))
    if not os.path.isfile(arg('pnp_calib')):
        raise RuntimeError(f"No PnP calibration at {arg('pnp_calib')}")
    calib = yaml.safe_load(open(arg('pnp_calib')))
    if (calib.get('image_width'), calib.get('image_height')) != (w, h):
        raise RuntimeError(f"{arg('pnp_calib')} was calibrated at {calib.get('image_width')}x"
                           f"{calib.get('image_height')}, color_profile is {w}x{h}: use the same profile")
    cam_h = float(calib['camera_position'][2])
    target = [float(arg('target_x')), float(arg('target_y')), float(arg('target_z'))]
    max_h, kill_h = float(arg('max_height')), float(arg('kill_height'))
    if max_h > 0.0 and target[2] > max_h - 0.2:
        raise RuntimeError(f'target_z {target[2]:.2f} m is too close to max_height {max_h:.2f} m (keep 0.2 m)')
    print(f'[hw_hold_pid] PID hover at {target} m, camera {cam_h:.2f} m, drone {drone} at {host}:{port}'
          f'{f" trims {trims}" if trims else ""}, marker_id {arg("marker_id")}, stick offsets '
          f'roll {offsets.get("rc_roll_offset", 0.0):+.0f} pitch {offsets.get("rc_pitch_offset", 0.0):+.0f}'
          f'{"" if offsets else " (none in drones_file)"}')

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(lf_share, 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': '1', 'color_profile': arg('color_profile'),
            'params': os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml'),
            **camera_depth_args(arg),
        }.items())
    localizer = Node(package='cam_testing', executable='arena_pnp_localizer.py', name='arena_pnp_localizer',
                     output='screen', emulate_tty=True, parameters=[{'calib': arg('pnp_calib')}])
    pnp = {'whycon_frame': 'arena', 'whycon_topic': '/whycode_node/markers_arena',
           'arena_offset_x': float(arg('arena_offset_x')), 'arena_offset_y': float(arg('arena_offset_y')),
           'arena_swap_xy': True, 'arena_sign_x': 1.0, 'arena_sign_y': -1.0, 'arena_sign_z': 1.0,
           'marker_id': int(arg('marker_id')), 'reacquire_radius': float(arg('reacquire_radius')),
           'marker_match_radius': 1.5,
           'yaw_refs_file': os.path.join(lf_share, 'config', 'marker_yaw_refs.yaml')}
    tof_remap = [] if flag('use_tof') else [(f'/{NS}/tof', f'/{NS}/tof_unused')]
    bridge = Node(package='drona_controller' if ours else LF, executable='pluto_msp_bridge',
                  name='pluto_msp_bridge', output='screen', emulate_tty=True,
                  parameters=[lf_params, {'drone_ns': NS, 'host': host, 'port': port,
                                       **({'trim_roll': trims[0], 'trim_pitch': trims[1]} if trims else {})}])
    estimator = Node(package='drona_controller' if ours else LF,
                     executable='hw_state_estimator' if ours else 'state_estimator', name='state_estimator',
                     output='screen', emulate_tty=True, parameters=[lf_params, pnp, {'drone_ns': NS}],
                     remappings=tof_remap)
    delay = float(arg('start_delay'))
    actions = [camera, localizer, bridge, TimerAction(period=delay, actions=[estimator])]
    actions += video_recorder(arg)

    if flag('log'):
        run_dir = make_run_dir(arg('log_dir'), 'hold_pid', {k: arg(k) for k in ARGS})
        print(f'[hw_hold_pid] logging to {run_dir}')
        actions.append(TimerAction(period=delay, actions=[
            run_logger(run_dir, [NS], marker_ids=[int(arg('marker_id'))], meas_topic=pnp['whycon_topic'],
                       frame=pnp, targets=target, params_file=params, drones_file=arg('drones_file'),
                       pnp_calib=arg('pnp_calib'),
                       meta=f"hw_hold_pid PID hover drone={drone} host={host} estimator={arg('estimator')} "
                            f"hold_time={arg('hold_time')} color_profile={arg('color_profile')}"),
            ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', os.path.join(run_dir, 'bag')]
                           + bag_topics(NS), output='log', sigterm_timeout='10', sigkill_timeout='15')]))
    if flag('rviz'):
        actions.append(TimerAction(period=delay, actions=viz_actions('task1', [NS], {
            'formation': 'none', 'task_label': 'HW HOLD|PID', 'camera_hfov': HFOV,
            'image_aspect': h / float(w)},
            camera_height=cam_h, use_sim_time=False, image_topic='/camera/camera/color/image_raw')))
    if not flag('mission'):
        print('[hw_hold_pid] mission:=false: no stabilizer, nothing arms')
        return actions

    stabilizer = Node(
        package='drona_controller', executable='pluto_stabilizer', name='pluto_stabilizer',
        output='screen', emulate_tty=True, remappings=tof_remap,
        parameters=[params, {'drone_ns': NS, 'auto_takeoff': True,
                             'target_x': target[0], 'target_y': target[1], 'target_z': target[2],
                             'max_height': max_h, 'kill_height': kill_h, **offsets}])
    mission = Node(
        package='drona_controller', executable='mission_node', name='pluto_mission',
        output='screen', emulate_tty=True,
        parameters=[{'drone_ns': NS, 'waypoints': target, 'hold_time': float(arg('hold_time')),
                     'tolerance': float(arg('tolerance')), 'land_at_end': True}])
    actions.append(TimerAction(period=delay + 2.0, actions=[stabilizer]))
    actions.append(TimerAction(period=delay + 3.0, actions=[mission]))
    return actions


ARGS = {
    'params': ('', 'parameter file (default: installed config/hardware_hold.yaml, the flown settings)'),
    'mission': ('true', 'false = props-off check: camera, localisation, link, EKF, logging; nothing arms'),
    'drone': ('pluto_1', 'which drone: pluto_1 .. pluto_8 (full name) = namespace; ip, port, trims from drones_file'),
    'estimator': ('line_formation', "line_formation: magis_ros_controller's bridge + state_estimator (their "
                  "hardware.yaml); drona: hw_state_estimator + our bridge as flown on 2026-11-28 (hardware_hold.yaml)"),
    'lf_params': ('', "line_formation's parameter file for its bridge + estimator (default: its config/hardware.yaml)"),
    'drones_file': (f'{SRC}/pluto_swarm_bridge/config/drones.yaml', 'drones.yaml'),
    'host': ('', 'override the drone IP (empty: from drone:=, else 192.168.4.1 = its own hotspot)'),
    'port': ('', 'override the MSP TCP port (empty: drones_file, else 23)'),
    'pnp_calib': (f'{SRC}/cam_testing/arena_pnp.yaml', "line_formation's PnP calibration; the one flown on "
                  "2026-11-28: drona_controller/config/arena_pnp_2026-11-27.yaml"),
    'color_profile': ('1280,720,60', 'must match the PnP calibration and a webcam lens file (1920,1080 / 1280,720)'),
    'arena_offset_x': ('-1.35', 'minus the arena centre in the calibration frame (centre ArUco marker)'),
    'arena_offset_y': ('-0.80', 'same, y'),
    'marker_id': ('-1', "the drone marker's WhyCode ID; -1 = any marker"),
    'reacquire_radius': ('0.5', 'after losing the marker, accept a fix only this close (m) to the last one'),
    'target_x': ('0.0', 'hover point (m, arena centre = 0)'),
    'target_y': ('0.0', 'hover point (m)'),
    'target_z': ('0.5', 'hover height (m)'),
    'hold_time': ('20.0', 's to hold once within tolerance, then land'),
    'tolerance': ('0.15', 'm: "arrived" radius before the hold timer starts'),
    'max_height': ('1.0', 'failsafe: above this height (m) the drone is landed'),
    'kill_height': ('1.5', 'failsafe: above this height (m) the motors are cut; 0 = off'),
    'start_delay': ('4.0', 's before the estimator starts (camera and MSP link come up first)'),
    'rviz': ('true', 'open RViz'),
    'log': ('true', 'run_logger (run.csv, events.csv, meta.json, flight report) + rosbag, in <log_dir>/hold_pid_<time>/'),
    'use_tof': ('true', 'true (as hw_hover): feed the downward ToF (MSP_ALTITUDE) to the estimator and '
                'stabilizer; false: hide it from both'),
    'log_dir': ('/ws/src/drona_swarm/logs/flights', 'where the run folder goes'),
    **VIDEO_ARGS,
}


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
                             + [OpaqueFunction(function=_setup)])
