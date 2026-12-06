import json
import os

import yaml
from launch_ros.actions import Node

PKG = 'magis_ros_controller'


def available_cpus():
    try:
        return sorted(os.sched_getaffinity(0))
    except (AttributeError, OSError):
        return list(range(os.cpu_count() or 1))


class CpuPlanner:

    def __init__(self, enabled, slice_size=2):
        self.enabled = enabled
        cpus = available_cpus()
        self.cpus = cpus[1:] if len(cpus) > 2 else cpus
        self.slice_size = max(1, min(slice_size, len(self.cpus)))
        self.next = 0

    def take(self):
        if not self.enabled or not self.cpus:
            return ''
        cores = [self.cpus[(self.next + k) % len(self.cpus)] for k in range(self.slice_size)]
        self.next = (self.next + self.slice_size) % len(self.cpus)
        return 'taskset -c ' + ','.join(str(c) for c in sorted(set(cores))) + ' '


def node(executable, name, params, prefix='', package=PKG, remappings=None, args=None):
    kw = {}
    if prefix:
        kw['prefix'] = prefix.strip()
    return Node(package=package, executable=executable, name=name, output='screen',
                parameters=params, remappings=remappings or [], arguments=args or [],
                emulate_tty=True, **kw)


CAMERA_INFO = os.path.join('camera_calibration', 'calibration', 'overhead_cam.yaml')


def repo_root():
    here = os.path.dirname(os.path.realpath(__file__))
    for root in (os.environ.get('PLUTO_WS_SRC'), os.path.join(here, '..', '..'),
                 '/ws/src/drona_swarm'):
        if root and os.path.isdir(os.path.join(root, 'magis_ros_controller')):
            return os.path.abspath(root)
    return os.path.abspath('.')


def flight_dir(ns):
    import time
    return os.path.join(repo_root(), 'flight_logs', time.strftime('%Y%m%d_%H%M%S') + f'_{ns}')


def load_fleet_config(
    network_yaml,
    default_ns='pluto_1',
    default_host='192.168.4.1',
    default_port=23,
    use_marker_ids_override='',
):
    data = {}
    if network_yaml and os.path.isfile(network_yaml):
        with open(network_yaml, encoding='utf-8') as fh:
            data = yaml.safe_load(fh) or {}

    raw_drones = data.get('drones')
    drones = []
    if isinstance(raw_drones, list) and raw_drones:
        for i, entry in enumerate(raw_drones):
            if not isinstance(entry, dict):
                continue
            d = dict(entry)
            d['ns'] = str(d.get('ns') or f'pluto_{i + 1}').strip('/')
            d['host'] = str(d.get('host') or d.get('drone_ip') or default_host)
            d['port'] = int(d.get('port') or d.get('drone_port') or default_port)
            d.setdefault('marker_id', i + 1)
            d.setdefault('tx_phase_ms', 10.0 * i)
            drones.append(d)

    if not drones:
        host = str(data.get('drone_ip') or default_host) if not default_host else default_host
        port = int(default_port or data.get('drone_port') or 23)
        drones = [{
            'ns': str(default_ns).strip('/'),
            'host': host,
            'port': port,
            'marker_id': 0,
            'tx_phase_ms': 0.0,
        }]

    ov = str(use_marker_ids_override).strip().lower()
    if ov in ('true', '1', 'yes'):
        use_ids = True
    elif ov in ('false', '0', 'no'):
        use_ids = False
    else:
        use_ids = bool(data.get('use_marker_ids', False))
    return drones, use_ids


def failsafe_node(hw_yaml, namespaces, prefix, vision_topic='/{ns}/whycon/markers'):
    return node('failsafe_node', 'failsafe_node',
                [hw_yaml, {'use_sim_time': False,
                           'drone_namespaces': list(namespaces),
                           'vision_topic': vision_topic}], prefix)


def association_node(hw_yaml, drones, use_marker_ids, whycon_topic='/whycode_node/markers',
                     extrinsics_path='', prefix=''):
    namespaces = [d['ns'] for d in drones]
    id_map = {str(int(d.get('marker_id', i + 1))): d['ns'] for i, d in enumerate(drones)}
    params = {
        'use_sim_time': False,
        'drone_namespaces': namespaces,
        'whycon_topic': whycon_topic,
        'use_marker_ids': bool(use_marker_ids),
        'marker_id_map': json.dumps(id_map),
        'extrinsics_path': extrinsics_path,
        'init_xs': [float(d.get('init_x', 0.0)) for d in drones],
        'init_ys': [float(d.get('init_y', 0.0)) for d in drones],
        'init_zs': [float(d.get('init_z', 0.05)) for d in drones],
    }
    return node('drone_association', 'drone_association', [hw_yaml, params], prefix)


def logger_nodes(hw_yaml, namespaces, run_dir, prefix, plot=True, log=True,
                 whycon_topic='/{ns}/whycon/markers'):
    ns_list = [namespaces] if isinstance(namespaces, str) else list(namespaces)
    out = []
    if plot and ns_list:
        out.append(node('flight_plotter', 'flight_plotter',
                        [{'drone_ns': ns_list[0], 'use_sim_time': False,
                          'run_dir': os.path.join(run_dir, 'plot')}], prefix, package='tester'))
    if log:
        common = {'use_sim_time': False, 'mode': 'hardware', 'timestamp_subdir': False,
                  'mode_subdir': False}
        out.append(node('sensor_logger', 'sensor_logger',
                        [hw_yaml, dict(common, drone_namespaces=ns_list,
                                       whycon_topic=whycon_topic,
                                       output_dir=os.path.join(run_dir, 'sensors'))],
                        prefix, package='output_logger'))
        out.append(node('trajectory_recorder', 'trajectory_recorder',
                        [hw_yaml, dict(common, drones=ns_list, auto_discover=False,
                                       output_dir=os.path.join(run_dir, 'trajectory'))],
                        prefix, package='output_logger'))
    return out


def _repo_file(rel):
    here = os.path.dirname(os.path.realpath(__file__))
    for root in (os.environ.get('PLUTO_WS_SRC'), os.path.join(here, '..', '..'),
                 '/ws/src/drona_swarm'):
        if root and os.path.isfile(os.path.join(root, rel)):
            return os.path.abspath(os.path.join(root, rel))
    return ''


def resolve_camera(cfg):
    url = cfg.get('camera_info_url') or ''
    if not url:
        path = _repo_file(CAMERA_INFO)
        url = 'file://' + path if path else ''
    calib = None
    if url.startswith('file://') and os.path.isfile(url[7:]):
        with open(url[7:]) as fh:
            calib = yaml.safe_load(fh) or {}
    size = (calib.get('image_width'), calib.get('image_height')) if calib else (None, None)
    for key, cal, default in (('image_width', size[0], 1280), ('image_height', size[1], 720)):
        given = str(cfg.get(key) or '').strip()
        if not given:
            cfg[key] = int(cal or default)
        else:
            cfg[key] = int(given)
            if cal and int(cal) != cfg[key]:
                raise RuntimeError(f'{key}:={cfg[key]} but {url} was calibrated at {cal}: '
                                   'leave image_width/height empty or re-calibrate')
    cfg['camera_info_url'] = url
    if cfg.get('camera') and not url:
        print('[hw_launch] WARNING: no camera_info (run: python3 '
              'camera_calibration/intrinsic_calibration.py). WhyCode skips frames until the '
              'camera is calibrated.')
    return cfg


def camera_nodes(cfg, prefix):
    cfg = resolve_camera(dict(cfg))
    out = []
    if cfg['camera']:
        stream = '://' in str(cfg['video_device'])
        cam = {'video_device': cfg['video_device'], 'image_width': cfg['image_width'],
               'image_height': cfg['image_height'], 'framerate': cfg['framerate'],
               'pixel_format': cfg['pixel_format'], 'camera_name': 'overhead_cam',
               'frame_id': 'overhead_cam_optical'}
        if cfg['camera_info_url']:
            cam['camera_info_url'] = cfg['camera_info_url']
        exe, pkg = ('stream_cam', PKG) if stream else ('usb_cam_node_exe', 'usb_cam')
        out.append(node(exe, 'overhead_cam', [cam], prefix, package=pkg,
                        remappings=[('image_raw', '/overhead_cam/image'),
                                    ('camera_info', '/overhead_cam/camera_info')]))
    if cfg['whycode']:
        wc_over = {'num_markers': cfg['num_markers'],
                   'use_gui': cfg['whycode_gui'],
                   'draw_coords': cfg['whycode_gui'],
                   'draw_segments': cfg['whycode_gui'],
                   'use_sim_time': False}
        if 'whycode_identify' in cfg:
            wc_over['identify'] = bool(cfg['whycode_identify'])
        out.append(node('whycode_node', 'whycode_node', [cfg['whycode_params'], wc_over],
                        prefix, package='whycode'))
    return out


def drone_nodes(hw_yaml, drone, prefix, whycon_topic, auto_takeoff, extra=None,
                allow_unmatched_single_marker=None):
    ns = drone['ns']
    common = {'use_sim_time': False, 'drone_ns': ns}
    bridge = {k: drone[k] for k in ('host', 'port', 'trim_roll', 'trim_pitch',
                                    'bind_device', 'bind_ip', 'aux1', 'tx_phase_ms') if k in drone}
    est = {'whycon_topic': whycon_topic.format(ns=ns)}
    if allow_unmatched_single_marker is not None:
        est['allow_unmatched_single_marker'] = bool(allow_unmatched_single_marker)
    for k in ('init_x', 'init_y', 'init_z'):
        if k in drone:
            est[k] = float(drone[k])
    stab = {'auto_takeoff': auto_takeoff}
    for src, dst in (('init_x', 'target_x'), ('init_y', 'target_y')):
        if src in drone:
            stab[dst] = float(drone[src])
    extra = extra or {}
    return [
        node('pluto_msp_bridge', f'msp_bridge_{ns}',
             [hw_yaml, common, bridge, extra.get('bridge', {})], prefix),
        node('state_estimator', f'state_estimator_{ns}',
             [hw_yaml, common, est, extra.get('estimator', {})], prefix),
        node('pluto_stabilizer', f'pluto_stabilizer_{ns}',
             [hw_yaml, common, stab, extra.get('stabilizer', {})], prefix),
    ]
