import math
import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drona_controller.tools import hw_params, swarm_config
from drona_controller.tools.run_logging import (VIDEO_ARGS, camera_depth_args, camera_hfov,
                                                logging_actions, run_logger,
                                                make_run_dir, video_recorder)
from drona_controller.tools.viz_launch import viz_actions

HFOV = camera_hfov()

PNP_CALIB = '/ws/src/drona_swarm/cam_testing/arena_pnp.yaml'
DRONES_YAML = '/ws/src/drona_swarm/pluto_swarm_bridge/config/drones.yaml'
LF = 'magis_ros_controller'


def _drone(arg):
    ns = arg('drone').strip('/')
    if not re.fullmatch(r'pluto_[1-8]', ns):
        raise RuntimeError(f'drone:={ns!r}: use the full name pluto_1 .. pluto_8 (as in drones.yaml)')
    entry = {}
    if os.path.isfile(arg('drones_file')):
        drones = (yaml.safe_load(open(arg('drones_file'))) or {}).get('drones') or []
        names = [str(d.get('name')) for d in drones]
        if ns not in names:
            raise RuntimeError(f"drone:={ns} is not in {arg('drones_file')} "
                               f"(have {', '.join(names)})")
        entry = drones[names.index(ns)]
    elif not arg('host'):
        raise RuntimeError(f"no {arg('drones_file')}: give host:=<ip>")
    host = arg('host') or str(entry.get('ip') or '')
    if not host:
        raise RuntimeError(f"{ns} has no ip in {arg('drones_file')}: run pluto_wifi_setup.py --check --write-ips, "
                           'or give host:=192.168.4.1 with the laptop on its hotspot')
    port = int(arg('port') or entry.get('port', 23))
    trim_roll = int(arg('trim_roll') or entry.get('trim_roll', 0))
    trim_pitch = int(arg('trim_pitch') or entry.get('trim_pitch', 0))
    offsets = {k: float(entry[k]) for k in ('rc_roll_offset', 'rc_pitch_offset') if entry.get(k) is not None}
    return ns, host, port, trim_roll, trim_pitch, offsets


def _setup(context):
    arg = lambda k: LaunchConfiguration(k).perform(context).strip()  # noqa: E731
    flag = lambda k: arg(k).lower() == 'true'  # noqa: E731
    share = get_package_share_directory('drona_controller')
    hw_yaml = os.path.join(share, 'config', 'hardware.yaml')
    cfg = arg('config')
    secs, per_drone = swarm_config.node_sections(cfg)
    layer = swarm_config.layer
    safe, vfc_over = hw_params.vf_cbf(hw_yaml, arg, secs['vf_cbf_formation'])
    lf_share = get_package_share_directory(LF)
    ours = arg('estimator') == 'drona'
    if arg('estimator') not in ('line_formation', 'drona'):
        raise RuntimeError(f"estimator:= line_formation or drona, got {arg('estimator')!r}")
    est_pkg = 'drona_controller' if ours else LF
    est_yaml = hw_yaml if ours else os.path.join(lf_share, 'config', 'hardware.yaml')
    ns, host, port, trim_roll, trim_pitch, offsets = _drone(arg)

    loc = arg('localization').lower()
    if loc not in ('pnp', 'camera'):
        raise RuntimeError(f"localization must be pnp or camera, got '{loc}'")
    w, h, _fps = (int(v) for v in arg('color_profile').split(','))
    aspect = h / float(w)

    cam_h = float(arg('camera_height'))
    if loc == 'pnp':
        if not os.path.isfile(arg('pnp_calib')):
            raise RuntimeError(f"No PnP calibration at {arg('pnp_calib')}: run "
                               'ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco '
                               f"color_profile:={arg('color_profile')}  (or localization:=camera)")
        c = yaml.safe_load(open(arg('pnp_calib')))
        if (c.get('image_width'), c.get('image_height')) != (w, h):
            raise RuntimeError(f"arena_pnp.yaml was calibrated at {c.get('image_width')}x{c.get('image_height')}, "
                               f"color_profile is {w}x{h}: use the same profile or recalibrate")
        cam_h = float(c['camera_position'][2])
    print(f'[hw_single_task2] localization {loc}, camera height {cam_h:.2f} m, image {w}x{h}, drone at '
          f'{ns} at {host}:{port} (trim roll {trim_roll}, pitch {trim_pitch}), stick offsets roll '
          f'{offsets.get("rc_roll_offset", 0.0):+.0f} pitch {offsets.get("rc_pitch_offset", 0.0):+.0f}'
          f'{"" if offsets else " (none in drones_file)"}')

    radius = float(arg('circle_radius'))
    cx, cy = float(arg('line_x')), float(arg('line_y'))
    if radius <= 0.0:
        raise RuntimeError('circle_radius:= must be > 0 m (one drone: no neighbour spacing to derive it from)')
    fit = min(float(arg('arena_size_x')) / 2.0 - abs(cx), float(arg('arena_size_y')) / 2.0 - abs(cy)) \
        - safe['arena_margin']
    if radius > fit:
        raise RuntimeError(f'ring r {radius:.2f} m about ({cx:+.2f}, {cy:+.2f}) leaves the arena box '
                           f"(arena_margin {safe['arena_margin']} m inside the net): max circle_radius {fit:.2f} m")
    period = float(arg('circle_period'))
    v_ring = radius * 2.0 * math.pi / period if period > 0 else 0.0
    if v_ring > float(arg('max_ring_speed')):
        raise RuntimeError(f'ring speed {v_ring:.2f} m/s (circle_radius {radius} m, circle_period {period:g} s) '
                           f"is over max_ring_speed {arg('max_ring_speed')} m/s: raise circle_period")
    slot = (cx + radius, cy)
    print(f'[hw_single_task2] ring r {radius:.2f} m about ({cx:+.2f}, {cy:+.2f}), slot ({slot[0]:+.2f}, {slot[1]:+.2f}), '
          + (f'{period:g} s per lap {"CCW" if flag("ccw") else "CW"} ({v_ring:.2f} m/s)' if period > 0
             else 'static ring') + f', arena allows r <= {fit:.2f} m')

    mission = flag('mission')
    run_dir = ''
    log = []
    if flag('record') or flag('log'):
        run_dir = make_run_dir(arg('log_dir'), 'hw_single_task2' if mission else 'hw_single_task2_bench',
                               {k: arg(k) for k in ARGS} | {
                                   'camera_height_used': cam_h, 'drone_used': ns,
                                   'host_used': host, 'port_used': port,
                                   'trim_used': [trim_roll, trim_pitch]})
        log = logging_actions(run_dir) if flag('record') else []
        print(f'[hw_single_task2] logging to {run_dir}')
    csv = os.path.join(run_dir, os.path.basename(run_dir) + '.csv') if run_dir else ''

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(lf_share, 'launch', 'hw_whycode.launch.py')),
        launch_arguments={'color_profile': arg('color_profile'), 'num_markers': '1',
                          'params': os.path.join(get_package_share_directory('whycode'), 'config',
                                                 'whycode_hw.yaml'),
                          **camera_depth_args(arg)}.items())
    nodes = [camera] + video_recorder(arg, os.path.join(run_dir, 'camera') if run_dir else '')
    est = {'drone_ns': ns, 'init_x': 0.0, 'init_y': 0.0}
    if loc == 'pnp':
        nodes.append(Node(package='cam_testing', executable='arena_pnp_localizer.py',
                          name='arena_pnp_localizer', output='screen',
                          parameters=[{'calib': arg('pnp_calib')}]))
        est.update(whycon_frame='arena', whycon_topic='/whycode_node/markers_arena',
                   arena_offset_x=float(arg('arena_offset_x')), arena_offset_y=float(arg('arena_offset_y')),
                   arena_swap_xy=True, arena_sign_x=1.0, arena_sign_y=-1.0,
                   arena_sign_z=1.0,
                   marker_match_radius=1.5)
    else:
        est.update(whycon_frame='camera', whycon_topic='/whycode_node/markers', camera_height=cam_h)
    est['yaw_refs_file'] = os.path.join(lf_share, 'config', 'marker_yaw_refs.yaml')
    bridge = Node(package=est_pkg, executable='pluto_msp_bridge', name='pluto_msp_bridge',
                  output='screen', parameters=[est_yaml, layer(
                      cfg, 'bridge', {}, swarm_config.for_drone(secs, per_drone, ns, 'bridge'), {
                          'drone_ns': ns, 'host': host, 'port': port,
                          'trim_roll': trim_roll, 'trim_pitch': trim_pitch})])
    tof_remap = [] if flag('use_tof') else [(f'/{ns}/tof', f'/{ns}/tof_unused')]
    estimator = Node(package=est_pkg, executable='state_estimator',
                     name=f'state_estimator_{ns}', output='screen', parameters=[est_yaml, layer(
                         cfg, 'estimator', {}, swarm_config.for_drone(secs, per_drone, ns, 'estimator'), est)],
                     remappings=tof_remap)
    nodes.append(bridge)
    delay = float(arg('start_delay'))
    timed = [TimerAction(period=delay, actions=[estimator])]
    if flag('log'):
        timed.append(TimerAction(period=delay, actions=[run_logger(
            run_dir, [ns], legacy_csv=csv,
            meas_topic=est['whycon_topic'], frame=est, targets=[slot[0], slot[1], float(arg('line_z'))],
            meta=f"hw_single_task2 SMC VF-CBF wave drone={ns} host={host} estimator={arg('estimator')} "
                 f"use_tof={arg('use_tof')} mission={arg('mission')} color_profile={arg('color_profile')}",
            params_file=hw_yaml, drones_file=arg('drones_file'),
            pnp_calib=arg('pnp_calib') if loc == 'pnp' else '',
            arena_size=(arg('arena_size_x'), arg('arena_size_y')))]))

    line_z = float(arg('line_z'))
    viz = []
    if flag('rviz'):
        viz = [TimerAction(period=delay, actions=viz_actions('task2', [ns], {
            'formation': 'circle', 'line_x': cx, 'line_y': cy,
            'line_z': line_z, 'delta': 0.6, 'circle_radius': radius,
            'wave_amplitude': float(arg('wave_amplitude')), 'task_label': 'HW TASK2|ours',
            'camera_hfov': HFOV, 'image_aspect': aspect,
            'wave_k': float(int(float(arg('k_wave'))) * (1 if flag('ccw') else -1)),
            'status_topic': '/task2_wave/status'},
            camera_height=cam_h, use_sim_time=False,
            image_topic='/camera/camera/color/image_raw'))]
    if not mission:
        print('[hw_single_task2] mission:=false: bench check only, nothing arms. Move the drone by hand and watch '
              f'/{ns}/state_estimate (x grows toward the image top, y toward the image left, z when lifted)')
        return log + nodes + timed + viz

    vz_up, vz_down = float(arg('max_climb')), float(arg('max_descent'))
    max_h, kill_h = float(arg('max_height')), float(arg('kill_height'))
    top = float(arg('line_z')) + float(arg('wave_amplitude'))
    if max_h > 0.0 and top > max_h - 0.15:
        raise RuntimeError(f'line_z + wave_amplitude = {top:.2f} m is too close to max_height {max_h:.2f} m '
                           '(keep 0.15 m): lower line_z / wave_amplitude')
    stabilizer = Node(package='drona_controller', executable='smc_stabilizer',
                      name=f'smc_stabilizer_{ns}', output='screen', remappings=tof_remap, parameters=[hw_yaml, {**layer(
                          cfg, 'stabilizer', {}, swarm_config.for_drone(secs, per_drone, ns, 'stabilizer'), {
                          'drone_ns': ns, 'auto_takeoff': False,
                          'target_x': slot[0], 'target_y': slot[1],
                          'target_z': line_z, 'smc_z_notch_wn': float(arg('smc_z_notch_wn')),
                          'max_climb': vz_up, 'max_descent': vz_down,
                          'max_height': max_h, 'kill_height': kill_h,
                          **offsets}),
                          **({'liftoff_climb': float(arg('liftoff_climb'))} if arg('liftoff_climb') else {})}])
    common = {'use_sim_time': False, 'drones': [ns], 'line_x': float(arg('line_x')),
              'line_y': float(arg('line_y')), 'line_z': line_z, 'delta': 0.6,
              'camera_height': cam_h, 'camera_hfov': HFOV, 'image_aspect': aspect}
    print(f"[{os.path.basename(__file__).split('.')[0]}] CBF: centres >= {100 * safe['d_s']:.1f} cm apart "
          f"(drone_diagonal {safe['drone_diagonal']} + cbf_margin {safe['cbf_margin']} m, hardware.yaml)")
    formation = Node(package='drona_controller', executable='vf_cbf_formation_node',
                     name='vf_cbf_formation', output='screen', parameters=[hw_yaml, hw_params.scoped('vf_cbf_formation', {**layer(
                         cfg, 'vf_cbf_formation', {'hold_s': 2.0, 'land': False, 'require_link': True},
                         secs['vf_cbf_formation'], {
                         **common, 'formation': 'circle', 'circle_radius': radius,
                         'arena_half_x': float(arg('arena_size_x')) / 2.0,
                         'arena_half_y': float(arg('arena_size_y')) / 2.0,
                         'start_timeout': 90.0,
                         'V_z': min(vz_up, vz_down), 'v_max_z': min(vz_up, vz_down),
                         'report_file': os.path.join(run_dir, 'vf_cbf_report.txt') if run_dir else ''}), **vfc_over})])
    wave = Node(package='drona_controller', executable='task2_wave_node', name='task2_wave',
                output='screen', parameters=[layer(cfg, 'wave', {'land': True}, secs['wave'], {
                    **common, 'formation': 'circle', 'circle_radius': radius,
                    'circle_period': period, 'k_wave': int(float(arg('k_wave'))), 'ccw': flag('ccw'),
                    'k_sigma': float(arg('k_sigma')),
                    'wave_amplitude': float(arg('wave_amplitude')), 'wave_period': float(arg('wave_period')),
                    'wave_cycles': float(arg('wave_cycles')), 'hold_s': float(arg('hold_s')),
                    'z_tol': float(arg('wave_z_tol')),
                    'max_descent': min(vz_up, vz_down),
                    'report_file': os.path.join(run_dir, 'wave_report.txt') if run_dir else ''})])
    timed.append(TimerAction(period=delay + 2.0, actions=[stabilizer]))
    timed.append(TimerAction(period=delay + 3.0, actions=[
        formation,
        RegisterEventHandler(OnProcessExit(target_action=formation, on_exit=lambda ev, _ctx: (
            [wave] if ev.returncode == 0 else
            [EmitEvent(event=Shutdown(reason='take-off did not start (see vf_cbf_formation log)'))]))),
        RegisterEventHandler(OnProcessExit(target_action=wave, on_exit=[TimerAction(
            period=8.0, actions=[EmitEvent(event=Shutdown(reason='hw task 2 finished'))])]))]))
    return log + nodes + timed + viz


ARGS = {
    'mission': ('true', 'false = bench check (props off): camera, localisation, link, EKF; nothing arms'),
    'drone': ('pluto_1', 'which drone: pluto_1 .. pluto_8 (full name): namespace, ip, port, trims, stick offsets from '
                         'drones_file'),
    'estimator': ('line_formation', "line_formation: magis_ros_controller's bridge + state_estimator; "
                  "drona: ours (drona_controller)"),
    'drones_file': (DRONES_YAML, 'pluto_swarm_bridge drones.yaml'),
    'form_tol_xy': ('', 'VF assembly done when the estimate is this close to the slot, m (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'form_tol_z': ('', 'VF assembly: height tolerance, m (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'wave_z_tol': ('0.06', 'wave start: every drone within this height of z0 (m; node default 0.04 waited 4.5 s '
                   'on 2026-11-28)'),
    'carrot_reset': ('', 'VF reference jumps back to the drone only if this far off, m (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'vf_speed': ('', 'VF field speed toward the slot, m/s (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'liftoff_climb': ('', 'fixed climb request until the drone leaves the floor (m/s); empty = hardware.yaml'),
    'host': ('', "override the IP (empty = drones.yaml; 192.168.4.1 = drone's own hotspot)"),
    'port': ('', 'override the MSP TCP port (empty = drones.yaml, 23)'),
    'trim_roll': ('', 'override the trim (empty = drones.yaml; find it on the bench)'),
    'trim_pitch': ('', 'override the trim (empty = drones.yaml)'),
    'localization': ('pnp', 'pnp = cam_testing PnP calibration (recommended), camera = camera_height only'),
    'pnp_calib': (PNP_CALIB, 'arena_pnp.yaml from arena_pnp_calibrate.launch.py'),
    'color_profile': ('1280,720,60', 'must match the PnP calibration and a webcam lens file (1920,1080 / 1280,720)'),
    'camera_height': ('3.05', 'lens above the floor (m), 10 ft; ignored with localization:=pnp'),
    'arena_offset_x': ('-1.35', 'pnp: minus the arena centre in the calibration frame (centre ArUco marker)'),
    'arena_offset_y': ('-0.80', 'pnp: same, y'),
    'arena_size_x': ('2.13', 'arena along world x / image vertical (m): 2.13 (7 ft, the value until 2026-12-02 20:24); the 2026-12-02 net is 1.75'),
    'arena_size_y': ('2.85', 'arena along world y / image width (m): 2.85 (285 cm, the 2026-12-02 net)'),
    'arena_margin': ('', 'keep the drone centre this far inside the net, m (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'line_x': ('0.0', 'ring centre (m, arena centre = 0)'),
    'line_y': ('0.0', 'ring centre (m)'),
    'line_z': ('0.9', 'ring height (m)'),
    'circle_radius': ('0.5', 'ring radius (m); the drone starts at the centre + radius along +x (image top)'),
    'circle_period': ('30.0', 's per lap of the ring (at full leader speed); 0 = static ring (wave only)'),
    'ccw': ('true', 'ring turns counter-clockwise seen from above (the camera image)'),
    'k_wave': ('1', 'wave crests round the ring'),
    'k_sigma': ('2.0', 'leader clock slow-down per m of tracking error'),
    'max_ring_speed': ('0.25', 'refuse rings faster than this (m/s): motion blur lost WhyCon at 0.5 m/s'),
    'wave_amplitude': ('0.25', 'wave A (m)'),
    'wave_period': ('6.2', 's (stretched to the firmware climb / descent limits)'),
    'wave_cycles': ('3', 'full-amplitude cycles'),
    'hold_s': ('3.0', 'hover after the wave before landing (s)'),
    'max_climb': ('0.15', 'climb-rate request limit (m/s); 0.15 keeps the throttle stick within ~1290-1710'),
    'max_descent': ('0.15', 'descent-rate request limit (m/s)'),
    'max_height': ('1.3', 'failsafe: above this height (m) the drone is landed'),
    'kill_height': ('1.8', 'failsafe: above this height (m) the motors are cut (the drone falls); 0 = off'),
    'smc_z_notch_wn': ('0.0', 'ALT_HOLD notch, identified on the simulated FC; 0 = off for first flights'),
    'use_tof': ('true', 'true (as hw_hold_pid): feed /<drone>/tof (MSP_ALTITUDE) to the estimator and '
                'stabilizer; false: hide it from both'),
    'start_delay': ('4.0', 's before the estimator starts (camera and MSP link first); stabilizer +2 s, '
                    'VF + CBF +3 s (as hw_hold_pid)'),
    'log': ('true', 'run_logger in the run folder: run.csv, events.csv, meta.json, <run>.csv, flight report'),
    'rviz': ('true', 'open RViz'),
    'record': ('true', 'rosbag + ros_log in the run folder'),
    'log_dir': ('/ws/src/drona_swarm/logs', 'where the run folder goes'),
    **VIDEO_ARGS,
}


def generate_launch_description():
    args = swarm_config.apply_config(ARGS, ('single_task2',))
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d)
                              for k, (v, d) in args.items()] + [OpaqueFunction(function=_setup)])
