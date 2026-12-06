import os
import re
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drona_controller.tools import hw_params
from drona_controller.tools.run_logging import VIDEO_ARGS, camera_depth_args, camera_hfov, run_logger, video_recorder
from drona_controller.tools.viz_launch import viz_actions

HFOV = camera_hfov()
SRC = '/ws/src/drona_swarm'
LF = 'magis_ros_controller'
X_VIEW, Y_VIEW = 0.5, 1.0


def bag_topics(names):
    t = ['/whycode_node/markers', '/whycode_node/markers_arena']
    for ns in names:
        t += [f'/{ns}/whycon/markers', f'/{ns}/state_estimate', f'/{ns}/state_estimate/vision_ok', f'/{ns}/imu',
              f'/{ns}/magis_attitude_deg', f'/{ns}/rc_command', f'/{ns}/flight_mode', f'/{ns}/setpoint',
              f'/{ns}/outer_loop_debug', f'/{ns}/tof',
              f'/{ns}/trajectory_ref']
    return t


def _drones(arg):
    names = [n for n in re.split(r'[\s,]+', arg('drones')) if n]
    if len(names) < 1:
        raise RuntimeError('drones:="pluto_A pluto_B": list the drones to fly (full names)')
    for n in names:
        if not re.fullmatch(r'pluto_[1-8]', n):
            raise RuntimeError(f'drones:= {n!r}: use the full names pluto_1 .. pluto_8 (as in drones.yaml)')
    if len(set(names)) != len(names):
        raise RuntimeError(f'drones:= lists a drone twice: {names}')
    path = arg('drones_file')
    if not os.path.isfile(path):
        raise RuntimeError(f'drones:= needs {path}')
    by_name = {str(x.get('name')): x for x in (yaml.safe_load(open(path)) or {}).get('drones') or []}
    ids_arg = [v for v in re.split(r'[\s,]+', arg('marker_ids')) if v]
    if ids_arg and len(ids_arg) != len(names):
        raise RuntimeError(f'marker_ids:= needs one ID per drone ({len(names)}), got {ids_arg}')
    out = []
    for i, n in enumerate(names):
        if n not in by_name:
            raise RuntimeError(f"{n} is not in {path} (have {', '.join(by_name)})")
        e = by_name[n]
        host = str(e.get('ip') or '')
        if not host:
            raise RuntimeError(f'{n} has no ip in {path}: run pluto_wifi_setup.py --check --write-ips')
        if ids_arg:
            mid, src = int(ids_arg[i]), 'marker_ids:='
        elif e.get('marker_id') is not None:
            mid, src = int(e['marker_id']), 'drones.yaml'
        else:
            mid, src = int(n.split('_')[1]), 'from its name'
        if not 1 <= mid <= 6:
            raise RuntimeError(f'{n}: marker ID {mid} ({src}) is not a hardware WhyCode ID (5-bit markers: 1..6)')
        out.append({'name': n, 'host': host, 'port': int(e.get('port', 23)),
                    'trims': (int(e.get('trim_roll', 0)), int(e.get('trim_pitch', 0))),
                    'offsets': {k: float(e[k]) for k in ('rc_roll_offset', 'rc_pitch_offset')
                                if e.get(k) is not None},
                    'marker_id': mid, 'marker_src': src,
                    'start': tuple(float(v) for v in e['start']) if e.get('start') is not None else None})
    ids = [d['marker_id'] for d in out]
    if len(set(ids)) != len(ids):
        raise RuntimeError('two drones would use the same marker ID: '
                           + ', '.join(f"{d['name']} {d['marker_id']} ({d['marker_src']})" for d in out)
                           + ': set marker_ids:= or marker_id in drones.yaml')
    if len(set(d['host'] for d in out)) != len(out):
        raise RuntimeError('two drones have the same IP in drones.yaml: ' + ', '.join(f"{d['name']} {d['host']}"
                                                                                       for d in out))
    return out


def _markers_in_file(arg):
    return int(arg('num_markers')) if arg('num_markers') else 0


def _targets(arg, n):
    z = float(arg('target_z'))
    txt = arg('targets')
    if txt:
        pts = [p for p in txt.split() if p]
        if len(pts) != n:
            raise RuntimeError(f'targets:= needs {n} points "x,y x,y ...", got {pts}')
        xy = [tuple(float(v) for v in p.split(',')) for p in pts]
        if any(len(p) != 2 for p in xy):
            raise RuntimeError(f'targets:= points are "x,y", got {txt!r}')
    else:
        s = float(arg('spacing'))
        xy = [(0.0, (i - (n - 1) / 2.0) * s) for i in range(n)]
    for i, (x, y) in enumerate(xy):
        if abs(x) > X_VIEW or abs(y) > Y_VIEW:
            raise RuntimeError(f'hold point {i} ({x:+.2f}, {y:+.2f}) is outside |x| <= {X_VIEW}, |y| <= {Y_VIEW} m')
    sep = float(arg('min_separation'))
    d_s = hw_params.vf_cbf_from_args(arg)[0]['d_s']
    if sep < d_s:
        raise RuntimeError(f'min_separation {sep} m is below the collision distance d_s {d_s:.3f} m '
                           '(config/hardware.yaml: drone_diagonal + cbf_margin)')
    for i in range(n):
        for j in range(i + 1, n):
            d = ((xy[i][0] - xy[j][0]) ** 2 + (xy[i][1] - xy[j][1]) ** 2) ** 0.5
            if d < sep:
                raise RuntimeError(f'hold points {i} and {j} are {d:.2f} m apart (min_separation {sep} m)')
    return [(x, y, z) for x, y in xy]


def _setup(context):
    arg = lambda k: LaunchConfiguration(k).perform(context).strip()  # noqa: E731
    flag = lambda k: arg(k).lower() == 'true'  # noqa: E731
    share = get_package_share_directory('drona_controller')
    lf_share = get_package_share_directory(LF)
    params = arg('params') or os.path.join(share, 'config', 'hardware.yaml')
    lf_params = arg('lf_params') or os.path.join(lf_share, 'config', 'hardware.yaml')
    drones = _drones(arg)
    names = [d['name'] for d in drones]
    targets = _targets(arg, len(drones))

    w, h, _fps = (int(v) for v in arg('color_profile').split(','))
    loc = arg('localization').lower()
    if loc not in ('pnp', 'camera'):
        raise RuntimeError(f"localization must be pnp or camera, got '{loc}'")
    cam_h = float(arg('camera_height'))
    if loc == 'pnp':
        if not os.path.isfile(arg('pnp_calib')):
            raise RuntimeError(f"No PnP calibration at {arg('pnp_calib')}: run ros2 launch cam_testing "
                               f"arena_pnp_calibrate.launch.py method:=aruco color_profile:={arg('color_profile')} "
                               '(or localization:=camera)')
        calib = yaml.safe_load(open(arg('pnp_calib')))
        if (calib.get('image_width'), calib.get('image_height')) != (w, h):
            raise RuntimeError(f"{arg('pnp_calib')} was calibrated at {calib.get('image_width')}x"
                               f"{calib.get('image_height')}, color_profile is {w}x{h}: use the same profile")
        cam_h = float(calib['camera_position'][2])
    print(f'[hw_swarm_hold] localization {loc}, camera height {cam_h:.2f} m, image {w}x{h}')
    max_h, kill_h = float(arg('max_height')), float(arg('kill_height'))
    if max_h > 0.0 and targets[0][2] > max_h - 0.2:
        raise RuntimeError(f'target_z {targets[0][2]:.2f} m is too close to max_height {max_h:.2f} m (keep 0.2 m)')
    for d, t in zip(drones, targets):
        o = d['offsets']
        print(f"[hw_swarm_hold] {d['name']} at {d['host']}:{d['port']} marker ID {d['marker_id']} ({d['marker_src']}) "
              f"-> hold ({t[0]:+.2f}, {t[1]:+.2f}, {t[2]:.2f}); stick offsets roll {o.get('rc_roll_offset', 0):+.0f} "
              f"pitch {o.get('rc_pitch_offset', 0):+.0f}{'' if o else ' (none in drones_file)'}")

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(lf_share, 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': str(max(len(drones), _markers_in_file(arg))), 'color_profile': arg('color_profile'),
            'params': os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml'),
            **camera_depth_args(arg),
        }.items())
    localizer = [Node(package='cam_testing', executable='arena_pnp_localizer.py', name='arena_pnp_localizer',
                      output='screen', emulate_tty=True, parameters=[{'z_offset': float(arg('cam_z_offset')), 'calib': arg('pnp_calib')}])] \
        if loc == 'pnp' else []
    router = Node(package='drona_controller', executable='marker_router', name='marker_router', output='screen',
                  emulate_tty=True,
                  parameters=[{'drone_namespaces': names, 'marker_ids': [d['marker_id'] for d in drones],
                               'input_topic': '/whycode_node/markers_arena' if loc == 'pnp'
                               else '/whycode_node/markers'}])
    delay = float(arg('start_delay'))
    stamp = time.strftime('%Y%m%d-%H%M%S')
    run_dir = os.path.join(arg('log_dir'), f'{stamp}_swarm')
    actions = [camera] + localizer + [router] + video_recorder(arg, os.path.join(run_dir, 'camera')
                                                               if flag('log') else '')
    estimators, stabilizers, loggers = [], [], []
    if flag('log'):
        os.makedirs(run_dir, exist_ok=True)
        with open(os.path.join(run_dir, 'run_args.yaml'), 'w') as fa:
            for k in ARGS:
                fa.write(f'{k}: {arg(k)!r}\n')
            fa.write(f'camera_height_used: {cam_h}\n')
            for d, t in zip(drones, targets):
                fa.write(f"{d['name']}: {{host: {d['host']}, marker_id: {d['marker_id']}, target: {list(t)}, "
                         f"offsets: {d['offsets']}}}\n")
        actions.insert(0, SetEnvironmentVariable('ROS_LOG_DIR', os.path.join(run_dir, 'ros_log')))
    if loc == 'pnp':
        frame = {'whycon_frame': 'arena',
                 'arena_offset_x': float(arg('arena_offset_x')), 'arena_offset_y': float(arg('arena_offset_y')),
                 'arena_swap_xy': True, 'arena_sign_x': 1.0, 'arena_sign_y': -1.0, 'arena_sign_z': 1.0}
    else:
        frame = {'whycon_frame': 'camera', 'camera_height': cam_h}
    for d, t in zip(drones, targets):
        ns = d['name']
        tof_remap = [] if flag('use_tof') else [(f'/{ns}/tof', f'/{ns}/tof_unused')]
        actions.append(Node(
            package=LF, executable='pluto_msp_bridge', name=f'pluto_msp_bridge_{ns}', output='screen',
            emulate_tty=True, parameters=[lf_params, {'drone_ns': ns, 'host': d['host'], 'port': d['port'],
                                                      'trim_roll': d['trims'][0], 'trim_pitch': d['trims'][1]}]))
        estimators.append(Node(
            package=LF, executable='state_estimator', name=f'state_estimator_{ns}', output='screen',
            emulate_tty=True, remappings=tof_remap,
            parameters=[lf_params, {
                'drone_ns': ns, 'init_x': (d['start'] or t)[0], 'init_y': (d['start'] or t)[1],
                **frame, 'whycon_topic': f'/{ns}/whycon/markers',
                'marker_match_radius': 1.0, 'reacquire_radius': float(arg('reacquire_radius')),
                'yaw_refs_file': os.path.join(lf_share, 'config', 'marker_yaw_refs.yaml')}]))
        if flag('mission'):
            stabilizers.append(Node(
                package='drona_controller', executable='smc_stabilizer', name=f'smc_stabilizer_{ns}',
                output='screen', emulate_tty=True, remappings=tof_remap,
                parameters=[params, {'drone_ns': ns, 'auto_takeoff': False,
                                     'target_x': t[0], 'target_y': t[1], 'target_z': t[2],
                                     'max_climb': float(arg('max_climb')), 'max_descent': float(arg('max_descent')),
                                     'smc_z_notch_wn': float(arg('smc_z_notch_wn')),
                                     'max_height': max_h, 'kill_height': kill_h, **d['offsets']}]))
    if flag('log'):
        loggers.append(run_logger(
            run_dir, names, marker_ids=[d['marker_id'] for d in drones], frame=frame,
            targets=[float(v) for t in targets for v in t],
            meta=f"hw_swarm_hold SMC hold_time={arg('hold_time')} use_tof={arg('use_tof')} localization={loc} "
                 f"color_profile={arg('color_profile')}",
            params_file=params, drones_file=arg('drones_file'), pnp_calib=arg('pnp_calib') if loc == 'pnp' else '',
            arena_size=(arg('arena_size_x'), arg('arena_size_y'))))
    actions.append(TimerAction(period=delay, actions=estimators + loggers))
    if flag('log'):
        actions.append(TimerAction(period=delay, actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', os.path.join(run_dir, 'bag')] + bag_topics(names),
            output='log', sigterm_timeout='10', sigkill_timeout='15')]))
        print(f'[hw_swarm_hold] logging to {run_dir}')
    if flag('rviz'):
        actions.append(TimerAction(period=delay, actions=viz_actions('task1', names, {
            'formation': 'none', 'task_label': 'HW SWARM HOLD|SMC', 'camera_hfov': HFOV,
            'image_aspect': h / float(w)},
            camera_height=cam_h, use_sim_time=False, image_topic='/camera/camera/color/image_raw')))
    if not flag('mission'):
        print('[hw_swarm_hold] mission:=false: no stabilizers, nothing arms. Move each drone by hand: the '
              'marker_id_router log shows how often each drone gets its marker, /<drone>/state_estimate where it is')
        return actions
    safe = hw_params.vf_cbf(params, arg)[0]
    speed = float(arg('speed')) if arg('speed') else safe['V_c']
    box = [float(arg('arena_size_x')) / 2.0 - safe['arena_margin'],
           float(arg('arena_size_y')) / 2.0 - safe['arena_margin']]
    print(f"[hw_swarm_hold] CBF: centres >= {100 * safe['d_s']:.1f} cm apart, box +-{box[0]:.2f} x +-{box[1]:.2f} m, "
          f"{speed} m/s to the points")
    hold = Node(package='drona_controller', executable='swarm_hold_node', name='swarm_hold', output='screen',
                emulate_tty=True,
                parameters=[{'drones': names, 'targets': [v for t in targets for v in t],
                             'hold_time': float(arg('hold_time')), 'tolerance': float(arg('tolerance')),
                             'lock_s': 2.0, 'assemble_timeout': float(arg('assemble_timeout')),
                             'speed': speed,
                             'vz': min(float(arg('max_climb')), float(arg('max_descent'))),
                             **{k: safe[k] for k in ('drone_diagonal', 'cbf_margin', 'cbf_gamma', 'cbf_gamma_box',
                                                     'v_max', 'lift_z', 'k_s', 'k_z', 'v_tot', 'a_max_ref',
                                                     'carrot_reset')},
                             'cbf_box': bool(safe.get('cbf_box', True)),
                             'box': box, 'z_max': max_h - 0.1}])
    actions.append(TimerAction(period=delay + 2.0, actions=stabilizers))
    actions.append(TimerAction(period=delay + 3.0, actions=[hold]))
    return actions


ARGS = {
    'drones': ('', 'drones to fly, full names: "pluto_4 pluto_7"'),
    'marker_ids': ('', 'WhyCode ID per drone, same order ("4 3"); empty: marker_id in drones.yaml, else the '
                   'number in the name'),
    'num_markers': ('', 'WhyCode markers to track; empty: the flown drones. More (parked markers in view) costs '
                    'detection rate: 6 searched for 2 in view gave 89 % of frames instead of 100 %'),
    'mission': ('true', 'false = props-off check: camera, IDs, links, EKFs, logging; nothing arms'),
    'targets': ('', 'hold point per drone "x,y x,y" (m, arena centre = 0); empty: a row along y, spacing apart'),
    'spacing': ('0.8', 'm between neighbours in the default row'),
    'min_separation': ('0.6', 'm: refuse hold points closer than this; never below d_s (config/hardware.yaml)'),
    'target_z': ('0.5', 'hold height (m), every drone'),
    'hold_time': ('20.0', 's to hold once every drone is within tolerance, then land all'),
    'tolerance': ('0.15', 'm: "arrived" radius, every drone'),
    'speed': ('', "m/s towards the points ('' = V_c of config/hardware.yaml /**/vf_cbf_formation)"),
    'arena_size_x': ('2.13', 'arena along world x / image vertical (m): 2.13 (7 ft, the value until 2026-12-02 20:24); the 2026-12-02 net is 1.75'),
    'arena_size_y': ('2.85', 'arena along world y / image width (m): 2.85 (285 cm, the 2026-12-02 net)'),
    'arena_margin': ('', 'm kept from the arena edge by the CBF (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'assemble_timeout': ('60.0', 's after the common take-off for every drone to reach its point, else land all'),
    'params': ('', 'smc_stabilizer parameter file (default: config/hardware.yaml, as hw_single_task1/2)'),
    'max_climb': ('0.15', 'climb-rate request limit (m/s), as hw_single_task1/2'),
    'max_descent': ('0.15', 'descent-rate request limit (m/s)'),
    'smc_z_notch_wn': ('0.0', 'ALT_HOLD notch; 0 = off, as flown'),
    'lf_params': ('', "line_formation's file for its bridge + estimator (default: its config/hardware.yaml)"),
    'drones_file': (f'{SRC}/pluto_swarm_bridge/config/drones.yaml', 'drones.yaml (ip, port, trims, offsets, '
                    'optional marker_id)'),
    'localization': ('pnp', 'pnp = cam_testing PnP calibration (recommended), camera = camera_height only'),
    'pnp_calib': (f'{SRC}/cam_testing/arena_pnp.yaml', 'PnP calibration (localization:=pnp)'),
    'color_profile': ('1280,720,60', 'must match the PnP calibration and a webcam lens file (1920,1080 / 1280,720)'),
    'camera_height': ('3.05', 'lens above the floor (m), 10 ft; ignored with localization:=pnp'),
    'cam_z_offset': ('-0.10', 'height correction of every marker (m, localization:=pnp): 2026-12-03 webcam read +0.10..+0.16 m on the floor; moved along its camera ray. 0 = off'),
    'arena_offset_x': ('-1.35', 'minus the arena centre in the calibration frame (centre ArUco marker)'),
    'arena_offset_y': ('-0.80', 'same, y'),
    'reacquire_radius': ('10.0', 'm: each estimator only gets its own marker ID, so it may re-acquire anywhere '
                         '(as swarm_control swarm_hover)'),
    'max_height': ('1.0', 'failsafe: above this height (m) a drone is landed (and with it every drone)'),
    'kill_height': ('1.5', 'failsafe: above this height (m) its motors are cut; 0 = off'),
    'start_delay': ('4.0', 's before the estimators start (camera and MSP links come up first)'),
    'rviz': ('true', 'open RViz'),
    'log': ('true', 'run_logger (run.csv, events.csv, meta.json) + one rosbag'),
    'use_tof': ('false', 'false (default here): ToF hidden from estimators / stabilizers. 2026-11-29/30: false '
                'height jumps of 0.8-2 m at lift-off came with ToF on (run-away / kill_height aborts)'),
    'log_dir': ('/ws/src/drona_swarm/logs/flights', 'where <time>_swarm/ goes'),
    **VIDEO_ARGS,
}


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
                             + [OpaqueFunction(function=_setup)])
