import importlib.util
import math
import os
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drona_controller.firmware import magis_model as mm
from drona_controller.formation import wave_leader as wl
from drona_controller.tools import hw_params, swarm_config
from drona_controller.tools.run_logging import VIDEO_ARGS, camera_depth_args, run_logger, video_recorder
from drona_controller.tools.viz_launch import viz_actions

_spec = importlib.util.spec_from_file_location(
    'hw_swarm_hold', os.path.join(os.path.dirname(os.path.realpath(__file__)), 'hw_swarm_hold.launch.py'))
swarm = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(swarm)

HFOV = swarm.HFOV
SRC = swarm.SRC
LF = swarm.LF
NAME = 'hw_swarm_task1'
PHASE_STEP = math.pi / 2.0


DELTA_MAX = 1.2
FIT_MARGIN = 0.02


THROTTLE_FLOOR = 1100


def descent_floor(max_descent, value=''):
    if str(value).strip().lower() not in ('', 'auto'):
        return float(value)
    return float(max(THROTTLE_FLOOR, mm.climb_cms_to_throttle(-max_descent * 100.0) - 5))


MARKER_MARGIN = 0.08


def camera_view(cam_h, z, aspect, margin=MARKER_MARGIN):
    half_y = (cam_h - z) * math.tan(HFOV / 2.0)
    return half_y * aspect - margin, half_y - margin


def calib_view(calib, z, offset, margin=MARKER_MARGIN, samples=41):
    env = {k: os.environ.get(k) for k in ('QT_QPA_PLATFORM_PLUGIN_PATH', 'QT_QPA_FONTDIR', 'LD_LIBRARY_PATH')}
    import cv2
    import numpy as np
    for k, v in env.items():
        if v is None:
            os.environ.pop(k, None)
        else:
            os.environ[k] = v
    K, D = np.array(calib['K'], float), np.array(calib['D'], float)
    R, _ = cv2.Rodrigues(np.array(calib['rvec'], float))
    c = -R.T @ np.array(calib['tvec'], float).reshape(3)
    w, h = int(calib['image_width']), int(calib['image_height'])

    def world(u, v):
        p = cv2.undistortPoints(np.array([[[u, v]]], float), K, D).reshape(2)
        d = R.T @ np.array([p[0], p[1], 1.0])
        q = c + (z - c[2]) / d[2] * d
        return q[1] + offset[1], -(q[0] + offset[0])
    us, vs = np.linspace(0, w - 1, samples), np.linspace(0, h - 1, samples)
    top = min(world(u, 0)[0] for u in us)
    bottom = max(world(u, h - 1)[0] for u in us)
    left = min(world(0, v)[1] for v in vs)
    right = max(world(w - 1, v)[1] for v in vs)
    return min(top, -bottom) - margin, min(left, -right) - margin


def check_wave(arg, shape, n, line_z, amp, max_descent):
    circle = shape['wave'].get('formation') == 'circle'
    p = wl.WaveParams(z0=line_z, amp=amp, period=float(arg('wave_period')), cycles=float(arg('wave_cycles')),
                      shape='circle' if circle else 'line', centre=(float(arg('line_x')), float(arg('line_y'))),
                      circle_period=float(shape['wave'].get('circle_period', 0.0)),
                      k_wave=int(shape['wave'].get('k_wave', 1)), ccw=bool(shape['wave'].get('ccw', True)))
    p.period = wl.stretch_period(p, max_descent)
    if circle:
        cx, cy, r = p.centre[0], p.centre[1], float(shape['wave']['circle_radius'])
        slots = {k: (cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)}
    else:
        u = math.radians(float(shape['wave']['line_dir']))
        slots = dict(enumerate(sorted(shape['slots'], key=lambda q: q[0] * math.cos(u) + q[1] * math.sin(u))))
    probs = wl.validate(p, slots, {k: k for k in slots}, max_descent=max_descent)
    if probs:
        raise RuntimeError('the wave would be refused after the take-off: ' + '; '.join(probs))
    return p.period


def line_slots(n, line_x, line_y, delta, angle_deg=90.0):
    ux, uy = math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))
    return [(line_x + (i - (n - 1) / 2.0) * delta * ux, line_y + (i - (n - 1) / 2.0) * delta * uy)
            for i in range(n)]


LINE_DIRS = ('horizontal', 'perpendicular', 'diagonal', 'anti_diagonal')


def line_angle(value, box):
    v = str(value).strip().lower().replace('-', '_').replace(' ', '_')
    diag = math.degrees(math.atan2(box[1], box[0]))
    named = {'horizontal': 90.0, 'y': 90.0, 'perpendicular': 0.0, 'vertical': 0.0, 'x': 0.0,
             'diagonal': diag, 'diag': diag, 'anti_diagonal': -diag, 'antidiagonal': -diag, 'anti': -diag}
    try:
        return named[v] if v in named else float(v)
    except ValueError:
        raise RuntimeError(f"line_dir:= {', '.join(LINE_DIRS)} or degrees from +x, got '{value}'") from None


CONFIG = swarm_config.CONFIG
config_path, load_config, node_sections, layer = (swarm_config.config_path, swarm_config.load_config,
                                                  swarm_config.node_sections, swarm_config.layer)


def apply_config(args, section, path=None):
    return swarm_config.apply_config(args, ('common', section), path)


def max_delta(n, line_x, line_y, angle_deg, box):
    if n < 2:
        return math.inf
    ux, uy = abs(math.cos(math.radians(angle_deg))), abs(math.sin(math.radians(angle_deg)))
    half = min((box[0] - abs(line_x)) / ux if ux > 1e-9 else math.inf,
               (box[1] - abs(line_y)) / uy if uy > 1e-9 else math.inf)
    return 2.0 * half / (n - 1)


def line_delta(value, n, line_x, line_y, angle_deg, box):
    if str(value).strip().lower() in ('', 'auto'):
        return round(min(DELTA_MAX, max_delta(n, line_x, line_y, angle_deg,
                                              (box[0] - FIT_MARGIN, box[1] - FIT_MARGIN))), 3)
    return float(value)


def check_line(n, line_x, line_y, delta, d_s, box, angle_deg=90.0):
    if n > 1 and delta < d_s:
        raise RuntimeError(f'delta {delta} m is below the collision distance d_s {d_s:.3f} m (config/hardware.yaml)'
                           ': fewer drones, a longer line (line_dir:=diag) or a larger arena')
    for i, (x, y) in enumerate(line_slots(n, line_x, line_y, delta, angle_deg)):
        if abs(x) > box[0] or abs(y) > box[1]:
            raise RuntimeError(f'slot {i} ({x:+.2f}, {y:+.2f}) is outside the arena box +-{box[0]:.2f} x '
                               f'+-{box[1]:.2f} m (arena size / 2 - arena_margin): lower delta (max '
                               f'{max_delta(n, line_x, line_y, angle_deg, box):.2f} m), move or turn the line')


def slot_order(arg_value, names):
    order = [v for v in arg_value.replace(',', ' ').split() if v]
    if order and sorted(order) != sorted(names):
        raise RuntimeError(f'slot_order:= must list exactly the flown drones {names} once each, got {order}')
    return order


def line_shape(arg, drones, safe, box):
    names = [d['name'] for d in drones]
    n = len(drones)
    lx, ly = float(arg('line_x')), float(arg('line_y'))
    ang = line_angle(arg('line_dir'), box)
    delta = line_delta(arg('delta'), n, lx, ly, ang, box)
    check_line(n, lx, ly, delta, safe['d_s'], box, ang)
    order = slot_order(arg('slot_order'), names)
    slots = line_slots(n, lx, ly, delta, ang)
    desc = (f'line at {ang:.1f} deg from +x through ({lx:+.2f}, {ly:+.2f}), {n} slots {delta:g} m apart'
            + (' (auto)' if arg('delta').lower() in ('', 'auto') else '') + ': '
            + ', '.join(f'({x:+.2f}, {y:+.2f})' for x, y in slots)
            + ('; ' + ', '.join(f'{ns} -> ({x:+.2f}, {y:+.2f})' for ns, (x, y) in zip(order, slots)) if order
               else '; slots in the drones\' order along the line at take-off'))
    if order:
        slots = [slots[order.index(ns)] for ns in names]
    return {'slots': slots, 'desc': desc, 'delta': delta, 'meta': f'delta={delta} line_dir={ang:.1f}',
            'formation': {'formation': 'line', 'line_dir': f'{ang:.4f}', 'slot_order': order or ['']},
            'wave_exe': 'task1_wave_node', 'wave_name': 'task1_wave', 'wave': {'line_dir': ang},
            'viz': {'formation': 'line', 'line_dir': ang, 'delta': delta, 'wave_k': PHASE_STEP / delta},
            'label': 'TASK1'}


def _plain(v):
    if isinstance(v, dict):
        return {k: _plain(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return type(v)(_plain(x) for x in v)
    if hasattr(v, 'tolist'):
        return v.tolist()
    return v


def _setup(context):
    return build(context, NAME, line_shape, ARGS)


def build(context, name, shape_fn, args_table):
    NAME = name  # noqa: N806
    arg = lambda k: LaunchConfiguration(k).perform(context).strip()  # noqa: E731
    flag = lambda k: arg(k).lower() == 'true'  # noqa: E731
    share = get_package_share_directory('drona_controller')
    lf_share = get_package_share_directory(LF)
    params = arg('params') or os.path.join(share, 'config', 'hardware.yaml')
    lf_params = arg('lf_params') or os.path.join(lf_share, 'config', 'hardware.yaml')
    hw_dir = arg('hw_params_dir')
    cfg = arg('config')
    secs, per_drone = node_sections(cfg)
    one = lambda ns, k: per_drone.get(ns, {}).get(k, {})  # noqa: E731

    def drone_params(ns):
        f = os.path.join(hw_dir, f'{ns}.yaml') if hw_dir else ''
        return f if f and os.path.isfile(f) else lf_params
    drones = swarm._drones(arg)
    names = [d['name'] for d in drones]
    n = len(drones)

    w, h, _fps = (int(v) for v in arg('color_profile').split(','))
    loc = arg('localization').lower()
    if loc not in ('pnp', 'camera'):
        raise RuntimeError(f"localization must be pnp or camera, got '{loc}'")
    cam_h = float(arg('camera_height'))
    if loc == 'pnp':
        if not os.path.isfile(arg('pnp_calib')):
            raise RuntimeError(f"No PnP calibration at {arg('pnp_calib')} (or localization:=camera)")
        calib = yaml.safe_load(open(arg('pnp_calib')))
        if (calib.get('image_width'), calib.get('image_height')) != (w, h):
            raise RuntimeError(f"{arg('pnp_calib')} was calibrated at {calib.get('image_width')}x"
                               f"{calib.get('image_height')}, color_profile is {w}x{h}: use the same profile")
        cam_h = float(calib['camera_position'][2])
    aspect = h / float(w)
    line_x, line_y, line_z = float(arg('line_x')), float(arg('line_y')), float(arg('line_z'))
    amp = float(arg('wave_amplitude'))
    safe, vfc_over = hw_params.vf_cbf(params, arg, secs['vf_cbf_formation'])
    arena_box = [float(arg('arena_size_x')) / 2.0 - safe['arena_margin'],
                 float(arg('arena_size_y')) / 2.0 - safe['arena_margin']]
    view = (calib_view(calib, line_z + amp, (float(arg('arena_offset_x')), float(arg('arena_offset_y'))))
            if loc == 'pnp' else camera_view(cam_h, line_z + amp, aspect))
    box = [min(arena_box[0], view[0]), min(arena_box[1], view[1])]
    shape = shape_fn(arg, drones, safe, box)
    shape = _plain(shape)
    delta = shape['delta']
    max_h, kill_h = float(arg('max_height')), float(arg('kill_height'))
    if max_h > 0.0 and line_z + amp > max_h - 0.15:
        raise RuntimeError(f'line_z + wave_amplitude = {line_z + amp:.2f} m is too close to max_height '
                           f'{max_h:.2f} m (keep 0.15 m): lower line_z / wave_amplitude')
    vz_wave = min(float(arg('max_climb')), float(arg('max_descent')))
    period = check_wave(arg, shape, n, line_z, amp, vz_wave)

    print(f"[{NAME}] localization {loc}, camera height {cam_h:.2f} m, height {line_z:.2f} m; camera view at the "
          f"wave top +-{view[0]:.2f} x +-{view[1]:.2f} m (less marker margin); wave period {period:.2f} s; "
          f"{shape['desc']}")
    for d in drones:
        o = d['offsets']
        print(f"[{NAME}] {d['name']} at {d['host']}:{d['port']} marker ID {d['marker_id']} ({d['marker_src']}); "
              f"stick offsets roll {o.get('rc_roll_offset', 0):+.0f} pitch {o.get('rc_pitch_offset', 0):+.0f}"
              f"{'' if o else ' (none in drones_file)'}")

    stamp = time.strftime('%Y%m%d-%H%M%S')
    run_dir = os.path.join(arg('log_dir'), f"{stamp}_{NAME.replace('hw_', '')}")
    log = flag('log')
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(lf_share, 'launch', 'hw_whycode.launch.py')),
        launch_arguments={
            'num_markers': str(max(n, swarm._markers_in_file(arg))), 'color_profile': arg('color_profile'),
            'params': os.path.join(get_package_share_directory('whycode'), 'config', 'whycode_hw.yaml'),
            **camera_depth_args(arg)}.items())
    localizer = [Node(package='cam_testing', executable='arena_pnp_localizer.py', name='arena_pnp_localizer',
                      output='screen', emulate_tty=True,
                      parameters=[{'z_offset': float(arg('cam_z_offset')), 'calib': arg('pnp_calib')}])] \
        if loc == 'pnp' else []
    router = Node(package='drona_controller', executable='marker_router', name='marker_router', output='screen',
                  emulate_tty=True, parameters=[{
                      'drone_namespaces': names, 'marker_ids': [d['marker_id'] for d in drones],
                      'input_topic': '/whycode_node/markers_arena' if loc == 'pnp' else '/whycode_node/markers'}])
    actions = [camera] + localizer + [router] + video_recorder(arg, os.path.join(run_dir, 'camera') if log else '')
    if log:
        os.makedirs(run_dir, exist_ok=True)
        with open(os.path.join(run_dir, 'run_args.yaml'), 'w') as fa:
            for k in args_table:
                fa.write(f'{k}: {arg(k)!r}\n')
            fa.write(f'camera_height_used: {cam_h}\n')
            fa.write(f'config_file: {CONFIG}\n')
            for d in drones:
                fa.write(f"{d['name']}: {{host: {d['host']}, marker_id: {d['marker_id']}, offsets: {d['offsets']}}}\n")
        actions.insert(0, SetEnvironmentVariable('ROS_LOG_DIR', os.path.join(run_dir, 'ros_log')))
    csv = os.path.join(run_dir, os.path.basename(run_dir) + '.csv') if log else ''

    if loc == 'pnp':
        frame = {'whycon_frame': 'arena',
                 'arena_offset_x': float(arg('arena_offset_x')), 'arena_offset_y': float(arg('arena_offset_y')),
                 'arena_swap_xy': True, 'arena_sign_x': 1.0, 'arena_sign_y': -1.0, 'arena_sign_z': 1.0}
    else:
        frame = {'whycon_frame': 'camera', 'camera_height': cam_h}
    slots = shape['slots']
    vz_up, vz_down = float(arg('max_climb')), float(arg('max_descent'))
    thr_min = descent_floor(vz_down, arg('throttle_min'))
    vz_takeoff = min(float(arg('takeoff_climb')), vz_up)
    estimators, stabilizers, loggers = [], [], []
    for i, d in enumerate(drones):
        ns = d['name']
        tof_remap = [] if flag('use_tof') else [(f'/{ns}/tof', f'/{ns}/tof_unused')]
        start = d['start'] or slots[i]
        actions.append(Node(
            package=LF, executable='pluto_msp_bridge', name=f'pluto_msp_bridge_{ns}', output='screen',
            emulate_tty=True, parameters=[drone_params(ns), layer(
                cfg, f'bridge ({ns})', {}, {**secs['bridge'], **one(ns, 'bridge')},
                {'drone_ns': ns, 'host': d['host'], 'port': d['port'],
                 'trim_roll': d['trims'][0], 'trim_pitch': d['trims'][1]})]))
        estimators.append(Node(
            package=LF, executable='state_estimator', name=f'state_estimator_{ns}', output='screen',
            emulate_tty=True, remappings=tof_remap,
            parameters=[drone_params(ns), layer(cfg, f'estimator ({ns})', {}, {**secs['estimator'], **one(ns, 'estimator')}, {
                'drone_ns': ns, 'init_x': start[0], 'init_y': start[1],
                **frame, 'whycon_topic': f'/{ns}/whycon/markers',
                'marker_match_radius': 1.0, 'reacquire_radius': float(arg('reacquire_radius')),
                'yaw_refs_file': os.path.join(lf_share, 'config', 'marker_yaw_refs.yaml')})]))
        if flag('mission'):
            stabilizers.append(Node(
                package='drona_controller', executable='smc_stabilizer', name=f'smc_stabilizer_{ns}',
                output='screen', emulate_tty=True, remappings=tof_remap,
                parameters=[params, layer(cfg, f'stabilizer ({ns})', {}, {**secs['stabilizer'], **one(ns, 'stabilizer')},
                                    {'drone_ns': ns, 'auto_takeoff': False,
                                     'target_x': slots[i][0], 'target_y': slots[i][1], 'target_z': line_z,
                                     'max_climb': vz_up, 'max_descent': vz_down, 'throttle_min': thr_min,
                                     'takeoff_max_climb': vz_takeoff,
                                     'smc_z_notch_wn': float(arg('smc_z_notch_wn')),
                                     'max_height': max_h, 'kill_height': kill_h, **d['offsets']})]))
    if log:
        loggers.append(run_logger(
            run_dir, names, legacy_csv=csv, marker_ids=[d['marker_id'] for d in drones], frame=frame,
            targets=[v for i in range(len(names)) for v in (slots[i][0], slots[i][1], line_z)],
            meta=f"{NAME} SMC VF-CBF wave {shape['meta']} line_z={line_z} A={amp} use_tof={arg('use_tof')} "
                 f"localization={loc}",
            params_file=params, drones_file=arg('drones_file'), pnp_calib=arg('pnp_calib') if loc == 'pnp' else '',
            arena_size=(arg('arena_size_x'), arg('arena_size_y'))))
    delay = float(arg('start_delay'))
    actions.append(TimerAction(period=delay, actions=estimators + loggers))
    if log:
        actions.append(TimerAction(period=delay, actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', os.path.join(run_dir, 'bag')]
            + swarm.bag_topics(names) + [f"/{shape['wave_name']}/status"],
            output='log', sigterm_timeout='10', sigkill_timeout='15')]))
        print(f'[{NAME}] logging to {run_dir}')
    if flag('rviz'):
        actions.append(TimerAction(period=delay, actions=viz_actions(shape['label'].lower(), names, {
            **shape['viz'], 'line_x': line_x, 'line_y': line_y, 'line_z': line_z,
            'wave_amplitude': amp, 'task_label': f"HW SWARM {shape['label']}|SMC n={n}",
            'keepout': safe['d_s'],
            'camera_hfov': HFOV, 'image_aspect': aspect, 'status_topic': f"/{shape['wave_name']}/status"},
            camera_height=cam_h, use_sim_time=False, image_topic='/camera/camera/color/image_raw')))
    if not flag('mission'):
        print(f'[{NAME}] mission:=false: no stabilizers, nothing arms. Move each drone by hand: marker_router shows '
              'how often each drone gets its marker, /<drone>/state_estimate where it is')
        return actions

    print(f"[{NAME}] climb / descent limit {vz_up:g} / {vz_down:g} m/s (take-off and assembly climb {vz_takeoff:g} "
          f"m/s), throttle stick {thr_min:.0f}-1825")
    print(f"[{NAME}] CBF (hardware.yaml): centres >= {100 * safe['d_s']:.1f} cm apart, box +-{box[0]:.2f} x +-{box[1]:.2f} m; "
          f"wave A {amp} m, T {arg('wave_period')} s, {arg('wave_cycles')} cycles")
    common = {'use_sim_time': False, 'drones': names, 'line_x': line_x, 'line_y': line_y, 'line_z': line_z,
              'delta': delta, 'camera_height': cam_h, 'camera_hfov': HFOV, 'image_aspect': aspect}
    formation = Node(package='drona_controller', executable='vf_cbf_formation_node', name='vf_cbf_formation',
                     output='screen', emulate_tty=True, parameters=[params, hw_params.scoped('vf_cbf_formation', {**layer(
                         cfg, 'vf_cbf_formation',
                         {'hold_s': 2.0, 'land': False,
                          'require_link': True},
                         secs['vf_cbf_formation'], {
                             **common, **shape['formation'],
                             'arena_half_x': float(arg('arena_size_x')) / 2.0,
                             'arena_half_y': float(arg('arena_size_y')) / 2.0,
                             'start_timeout': float(arg('start_timeout')),
                             'assemble_timeout': float(arg('assemble_timeout')),
                             'V_z': min(vz_takeoff, vz_down), 'v_max_z': min(vz_takeoff, vz_down),
                             'report_file': os.path.join(run_dir, 'vf_cbf_report.txt') if log else ''}),
                         **vfc_over})])
    wave = Node(package='drona_controller', executable=shape['wave_exe'], name=shape['wave_name'], output='screen',
                emulate_tty=True, parameters=[layer(cfg, 'wave', {'land': True}, secs['wave'], {
                    **common, **shape['wave'],
                    'wave_amplitude': amp, 'wave_period': float(arg('wave_period')),
                    'wave_cycles': float(arg('wave_cycles')), 'hold_s': float(arg('hold_s')),
                    'z_tol': float(arg('wave_z_tol')),
                    'clock': 'tcpf' if flag('sync_clock') else 'leader',
                    'align_tol': float(safe['form_tol_xy']),
                    'max_descent': min(vz_up, vz_down),
                    'report_file': os.path.join(run_dir, 'wave_report.txt') if log else ''})])
    guard = Node(package='drona_controller', executable='swarm_guard', name='swarm_guard', output='screen',
                 emulate_tty=True, parameters=[layer(cfg, 'swarm_guard', {}, secs['swarm_guard'], {
                     'drones': names,
                     'marker_frame': 'arena' if loc == 'pnp' else 'camera'})])
    end = lambda why, after=0.0: [TimerAction(period=after, actions=[EmitEvent(event=Shutdown(reason=why))])]  # noqa: E731
    actions.append(TimerAction(period=delay + 2.0, actions=stabilizers))
    actions.append(TimerAction(period=delay + 3.0, actions=[
        guard, formation,
        RegisterEventHandler(OnProcessExit(target_action=formation, on_exit=lambda ev, _ctx: (
            [wave] if ev.returncode == 0 else end('take-off did not start (see vf_cbf_formation log)')))),
        RegisterEventHandler(OnProcessExit(target_action=wave, on_exit=end(f'{NAME} finished', 8.0))),
        RegisterEventHandler(OnProcessExit(target_action=guard, on_exit=end('every drone landed (swarm_guard)', 2.0))),
    ]))
    return actions


ARGS = {
    'drones': ('', 'drones to fly, full names: "pluto_4 pluto_7"'),
    'marker_ids': ('', 'WhyCode ID per drone, same order; empty: marker_id in drones.yaml, else the number in the name'),
    'num_markers': ('', 'WhyCode markers to track; empty: the flown drones (parked markers in view: add them)'),
    'mission': ('true', 'false = props-off check: camera, IDs, links, EKFs, logging; nothing arms'),
    'line_x': ('0.0', 'line centre (m, arena centre = 0)'),
    'line_y': ('0.0', 'line centre (m)'),
    'line_dir': ('diagonal', 'horizontal = along the image width (world y); perpendicular = along the image height '
                 '(world x); diagonal = corner to corner of the arena box, image bottom-right to top-left; '
                 'anti_diagonal = the other corners; or degrees from +x (image top) toward +y (image left)'),
    'line_z': ('0.9', 'formation height (m)'),
    'delta': ('auto', 'm between neighbouring slots; auto = as wide as the box allows, at most 1.2 m '
              '(>= drones.yaml d_s; 0.8 m: neighbours disturb each other)'),
    'slot_order': ('', 'drones in slot order from the negative end of the line (diag: the -x -y corner, image '
                   'bottom right), e.g. "pluto_7 pluto_4"; empty: their order along the line (no crossing)'),
    'wave_amplitude': ('0.30', 'wave A (m): 0.60 - 1.20 m at line_z 0.9. The period is stretched to the climb / '
                       'descent limit: T = 2 pi A / (0.9 limit) -> 0.30 m at 0.20 m/s ~10.5 s (0.25 m: 8.7 s, '
                       'flown 12-01 170429; 0.35 m at 0.15 m/s: 16.3 s)'),
    'wave_period': ('6.2', 's (stretched to the climb / descent limits)'),
    'wave_cycles': ('3', 'full-amplitude cycles'),
    'hold_s': ('3.0', 'hover after the wave before landing (s)'),
    'wave_z_tol': ('0.06', 'wave start: every drone within this height of line_z (m)'),
    'sync_clock': ('false', "true: shared virtual clock (TCPF, line_formation's sync_clock): every drone runs its own "
                            'wave time, a drone lagging along its path slows its clock and consensus slows the others; '
                            'false: one leader clock slowed by the worst error (k_sigma)'),
    'vf_speed': ('', 'VF field speed toward the slots, m/s (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'form_tol_xy': ('', 'assembly done and wave start: every drone this close to its slot, m (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'form_tol_z': ('', 'assembly: height tolerance, m (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'cbf_gamma': ('', 'CBF rate between drones, 1/s (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'cbf_gamma_box': ('', 'CBF rate at the arena box edge, 1/s (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'carrot_reset': ('', 'reference jumps back to a drone only if this far off, m (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'start_timeout': ('90.0', 's to wait for every drone (link, lock, WAIT_LOCK) before giving up, nothing flies'),
    'assemble_timeout': ('60.0', 's for the assembly; then the wave starts from where the drones are'),
    'arena_size_x': ('2.13', 'arena along world x / image vertical (m): 2.13 (7 ft, the value until 2026-12-02 20:24); the 2026-12-02 net is 1.75'),
    'arena_size_y': ('2.85', 'arena along world y / image width (m): 2.85 (285 cm, the 2026-12-02 net)'),
    'arena_margin': ('', 'm kept from the arena edge by the CBF (default '' = config/hardware.yaml /**/vf_cbf_formation)'),
    'params': ('', 'smc_stabilizer parameter file (default: config/hardware.yaml)'),
    'hw_params_dir': (f'{SRC}/pluto_swarm_bridge/config/hw_params',
                      'per-drone bridge + estimator files <name>.yaml (line_formation hw_params); a drone '
                      'without one uses lf_params; empty = lf_params for all'),
    'lf_params': ('', "line_formation's file for its bridge + estimator (default: its config/hardware.yaml)"),
    'drones_file': (f'{SRC}/pluto_swarm_bridge/config/drones.yaml', 'drones.yaml (ip, port, trims, offsets, '
                    'marker_id, safety)'),
    'max_climb': ('0.20', 'climb-rate request limit of the wave (m/s): stick ~1770 (cap 1825); 0.15 = hw_single_task1'),
    'takeoff_climb': ('0.15', 'climb-rate limit from take-off until each drone first reaches line_z (m/s): lift and '
                      'assembly; max_climb only for the wave (0.20 at take-off: pluto_4 run-away 12-01)'),
    'max_descent': ('0.20', 'descent-rate request limit (m/s); throttle_min follows it'),
    'throttle_min': ('auto', 'lowest throttle stick; auto = the stick of the full max_descent request (~1148 '
                     'for 0.20 m/s); the stabilizer default 1275 caps descent at ~0.12 m/s'),
    'smc_z_notch_wn': ('0.0', 'ALT_HOLD notch; 0 = off, as flown'),
    'max_height': ('1.45', 'failsafe: above this height (m) a drone is landed (and with it every drone); must be '
                   '>= line_z + wave_amplitude + 0.15'),
    'kill_height': ('2.0', 'failsafe: above this height (m) its motors are cut; 0 = off'),
    'use_tof': ('false', 'false: ToF hidden from estimators / stabilizers (as hw_swarm_hold)'),
    'reacquire_radius': ('10.0', 'm: each estimator only gets its own marker ID, so it may re-acquire anywhere'),
    'localization': ('pnp', 'pnp = cam_testing PnP calibration (recommended), camera = camera_height only'),
    'pnp_calib': (f'{SRC}/cam_testing/arena_pnp.yaml', 'PnP calibration (localization:=pnp)'),
    'color_profile': ('1280,720,60', 'must match the PnP calibration and a webcam lens file (1920,1080 / 1280,720)'),
    'camera_height': ('3.05', 'lens above the floor (m); ignored with localization:=pnp'),
    'cam_z_offset': ('-0.10', 'height correction of every marker (m, localization:=pnp): 2026-12-03 webcam read '
                              '+0.10..+0.16 m on the floor; moved along its camera ray. 0 = off'),
    'arena_offset_x': ('-1.35', 'minus the arena centre in the calibration frame (centre ArUco marker)'),
    'arena_offset_y': ('-0.80', 'same, y'),
    'start_delay': ('4.0', 's before the estimators start (camera and MSP links first); SMC +2 s, mission +3 s'),
    'rviz': ('true', 'open RViz'),
    'log': ('true', 'run_logger (run.csv, events.csv, meta.json), reports, one rosbag'),
    'log_dir': ('/ws/src/drona_swarm/logs/flights', f'where <time>_swarm_task1/ goes'),
    **VIDEO_ARGS,
}


def generate_launch_description():
    args = apply_config(ARGS, 'task1')
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in args.items()]
                             + [OpaqueFunction(function=_setup)])
