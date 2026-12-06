import os
import time

from launch.actions import ExecuteProcess, SetEnvironmentVariable
from launch_ros.actions import Node

DEFAULT_LOG_DIR = '/ws/src/drona_swarm/logs'
BAG_REGEX = (r'/(clock|whycode_node/markers.*|pluto_[0-9]+/.*|task[12]_wave/.*|vf_cbf_formation/.*'
             r'|swarm_formation/.*|swarm_guard/events)')


def make_run_dir(log_dir, name, args):
    run_dir = os.path.join(log_dir or DEFAULT_LOG_DIR, f"{name}_{time.strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(run_dir, exist_ok=True)
    with open(os.path.join(run_dir, 'run_args.yaml'), 'w') as f:
        for k, v in args.items():
            f.write(f'{k}: {v!r}\n' if isinstance(v, str) else f'{k}: {v}\n')
    return run_dir


def logging_actions(run_dir):
    return [
        SetEnvironmentVariable('ROS_LOG_DIR', os.path.join(run_dir, 'ros_log')),
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '-o', os.path.join(run_dir, 'bag'),
                            '-e', BAG_REGEX],
                       output='log', sigterm_timeout='10', sigkill_timeout='15'),
    ]


VIDEO_ARGS = {
    'video': ('false', 'true: record colour + aligned depth + intrinsics at video_fps (cam_testing '
                       'realsense_recorder.py); turns the camera depth stream on'),
    'video_fps': ('10', 'frames per second for video:=true (1-30)'),
    'depth_profile': ('848,480,30', 'depth stream WxH,fps for video:=true; same fps as color_profile'),
}


def camera_hfov():
    import math

    import yaml
    from ament_index_python.packages import get_package_share_directory
    share = get_package_share_directory('cam_testing')
    path = os.path.join(share, 'webcam_intrinsics.yaml')
    c = yaml.safe_load(open(path))
    return 2.0 * math.atan(c['image_width'] / 2.0 / float(c['camera_matrix']['data'][0]))


def camera_depth_args(arg):
    on = arg('video').lower() == 'true'
    return {'depth': 'true' if on else 'false', 'depth_profile': arg('depth_profile')}


def video_recorder(arg, out_dir=''):
    if arg('video').lower() != 'true':
        return []
    from launch_ros.actions import Node
    cmd = ['--fps', arg('video_fps')] + (['--out-dir', out_dir] if out_dir else [])
    print(f'[video] recording colour + depth at {arg("video_fps")} fps -> {out_dir or "logs/recordings/"}')
    return [Node(package='cam_testing', executable='realsense_recorder.py', name='realsense_recorder',
                 output='screen', emulate_tty=True, arguments=cmd)]


FRAME_KEYS = ('whycon_frame', 'arena_offset_x', 'arena_offset_y', 'arena_swap_xy', 'arena_sign_x', 'arena_sign_y',
              'arena_sign_z', 'camera_height', 'camera_x', 'camera_y')


def run_logger(out_dir, drones, *, sim=False, legacy_csv='', marker_ids=None, meas_topic='/{ns}/whycon/markers',
               frame=None, targets=None, meta='', params_file='', overrides=None, drones_file='', pnp_calib='',
               intrinsics_file='', arena_size=None, report=None, use_sim_time=None):
    import json
    p = {'drones': list(drones), 'out_dir': out_dir, 'is_sim': bool(sim), 'meas_topic': meas_topic,
         'report': bool(len(drones) == 1 if report is None else report),
         'run_args_file': os.path.join(out_dir, 'run_args.yaml'),
         'use_sim_time': bool(sim if use_sim_time is None else use_sim_time)}
    if legacy_csv:
        p['legacy_csv'] = legacy_csv
    if marker_ids:
        p['marker_ids'] = [int(m) for m in marker_ids]
    for k, v in (frame or {}).items():
        if k in FRAME_KEYS:
            p[k] = v if isinstance(v, (bool, str)) else float(v)
    if targets:
        p['targets'] = [float(v) for v in targets]
    if not sim and not intrinsics_file:
        try:
            from ament_index_python.packages import get_package_share_directory
            intrinsics_file = os.path.join(get_package_share_directory('cam_testing'), 'webcam_intrinsics.yaml')
        except Exception:
            intrinsics_file = ''
    for k, v in (('meta', meta), ('params_file', params_file), ('drones_file', drones_file),
                 ('pnp_calib', pnp_calib), ('intrinsics_file', intrinsics_file)):
        if v:
            p[k] = str(v)
    if overrides:
        p['overrides'] = json.dumps(overrides, default=str)
    if arena_size:
        p['arena_size_x'], p['arena_size_y'] = float(arena_size[0]), float(arena_size[1])
    return Node(package='drona_controller', executable='run_logger', name='run_logger', output='screen',
                emulate_tty=True, parameters=[p])


def launch_run_logger(context, name, drones, **kw):
    cfg = dict(context.launch_configurations)
    if str(cfg.get('log', 'true')).lower() != 'true':
        return []
    run_dir = make_run_dir(cfg.get('log_dir') or DEFAULT_LOG_DIR, name, cfg)
    print(f'[{name}] run_logger -> {run_dir}')
    return [run_logger(run_dir, drones, **kw)]
