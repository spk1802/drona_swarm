#!/usr/bin/env python3

import csv
import glob
import json
import math
import os
import shutil
import signal
import subprocess
import threading
import time
from collections import deque
from functools import partial

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import (BatteryState, CameraInfo, FluidPressure, Image, Imu, LaserScan,
                             MagneticField)
from std_msgs.msg import Bool, Float64MultiArray, Int16MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

try:
    from whycode_interfaces.msg import MarkerArray
except ImportError:
    MarkerArray = None

try:
    import cv2
except ImportError:
    cv2 = None

NAN = float('nan')

SUMMARY_HEADER = ['drone', 'topic', 'n', 'rate_hz', 'lat_mean_ms', 'lat_p50_ms', 'lat_p95_ms',
                  'lat_p99_ms', 'lat_max_ms', 'period_std_ms', 'max_gap_ms', 'gaps_over_2x',
                  'negative_latency']


class LatencyTracker:

    def __init__(self, keep=200000):
        self.lat = deque(maxlen=keep)
        self.per = deque(maxlen=keep)
        self.recent = deque(maxlen=60)
        self.count = 0
        self.neg = 0
        self.first = None
        self.last = None

    def update(self, t_recv, latency=None):
        period = NAN
        if self.last is not None:
            period = t_recv - self.last
            if period >= 0.0:
                self.per.append(period)
        if self.first is None:
            self.first = t_recv
        self.last = t_recv
        self.count += 1
        self.recent.append(t_recv)
        if latency is not None and math.isfinite(latency):
            self.lat.append(latency)
            if latency < 0.0:
                self.neg += 1
        return period

    def hz(self):
        if len(self.recent) < 2 or self.recent[-1] <= self.recent[0]:
            return 0.0
        return (len(self.recent) - 1) / (self.recent[-1] - self.recent[0])

    def mean_ms(self):
        return 1000.0 * float(np.mean(self.lat)) if self.lat else NAN

    def summary(self):
        out = dict.fromkeys(SUMMARY_HEADER[2:], NAN)
        out['n'] = self.count
        if self.count > 1 and self.last > self.first:
            out['rate_hz'] = (self.count - 1) / (self.last - self.first)
        if self.lat:
            lat = 1000.0 * np.asarray(self.lat)
            out.update(lat_mean_ms=lat.mean(), lat_p50_ms=np.percentile(lat, 50),
                       lat_p95_ms=np.percentile(lat, 95), lat_p99_ms=np.percentile(lat, 99),
                       lat_max_ms=lat.max())
        out['negative_latency'] = self.neg
        if self.per:
            per = np.asarray(self.per)
            med = float(np.median(per))
            out['period_std_ms'] = 1000.0 * per.std()
            out['max_gap_ms'] = 1000.0 * per.max()
            out['gaps_over_2x'] = int(np.sum(per > 2.0 * med)) if med > 0.0 else 0
        return out


class DroneState:

    def __init__(self):
        self.roll = 0.0
        self.pitch = 0.0
        self.have_imu_orientation = False
        self.last_height = None
        self.tof_invalid = 0
        self.baro_buf = []
        self.baro_ref = None
        self.vision_ok = None
        self.yaw_valid = None
        self.yaw_world_aligned = None
        self.mode = None
        self.accel_bias = (NAN, NAN, NAN)
        self.have_assoc_whycon = False
        self.last_whycon_stamp = None


def fmt_stat(v):
    if isinstance(v, float) and math.isnan(v):
        return ''
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    return f'{v:.3f}'


def fmt_num(v, fmt='.4f'):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return ''
    return format(v, fmt)


def quat_to_euler(qx, qy, qz, qw):
    roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
    s = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
    pitch = math.asin(s)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return roll, pitch, yaw


def cov_std(cov, idx):
    if len(cov) <= idx:
        return NAN
    v = float(cov[idx])
    return math.sqrt(v) if math.isfinite(v) and v > 0.0 else NAN


def patch_stats(depth, v0, v1, u0, u1):
    h, w = depth.shape
    patch = depth[max(0, v0):min(h, v1), max(0, u0):min(w, u1)]
    vals = patch[np.isfinite(patch)]
    if vals.size == 0:
        return NAN, NAN, 0
    return float(np.median(vals)), float(np.std(vals)), int(vals.size)


def repo_dir():
    here = os.path.dirname(os.path.realpath(__file__))
    for root in (os.environ.get('PLUTO_WS_SRC'),
                 os.path.join(here, '..', '..', 'drona_swarm'),
                 '/ws/src/drona_swarm', '/ws/drona_swarm'):
        if root and os.path.isdir(os.path.join(root, 'magis_ros_controller')):
            return os.path.abspath(root)
    return ''


def default_config_dirs():
    root = repo_dir()
    if not root:
        return ['']
    return [os.path.join(root, 'magis_ros_controller', 'config'),
            os.path.join(root, 'camera_calibration')]


def get_git_commit():
    try:
        out = subprocess.check_output(
            ['git', '-C', repo_dir() or '.', 'rev-parse', '--short', 'HEAD'],
            stderr=subprocess.DEVNULL, timeout=1.0)
        return out.decode('utf-8').strip()
    except Exception:
        return None


class SensorLogger(Node):
    def __init__(self):
        super().__init__('sensor_logger')
        d = self.declare_parameter
        root = repo_dir()
        d('output_dir', os.path.join(root, 'flight_logs') if root else './logs')
        d('timestamp_subdir', True)
        d('mode_subdir', True)
        d('mode', 'hardware')
        d('config_dirs', default_config_dirs())
        d('drone_namespaces', ['pluto_1'])
        d('imu_topic', '/{ns}/imu')
        d('tof_topic', '/{ns}/tof')
        d('baro_topic', '')
        d('mag_topic', '')
        d('attitude_topic', '/{ns}/magis_attitude_deg')
        d('estimate_topic', '/{ns}/state_estimate')
        d('bias_topic', '/{ns}/state_estimate/accel_bias')
        d('rc_topic', '/{ns}/rc_command')
        d('target_topic', '/{ns}/control_target')
        d('setpoint_topic', '/{ns}/setpoint')
        d('trajectory_ref_topic', '/{ns}/trajectory_ref')
        d('debug_topic', '/{ns}/outer_loop_debug')
        d('msp_stats_topic', '/{ns}/msp_stats')
        d('sync_state_topic', '/{ns}/sync_state')
        d('swarm_sync_topic', '/swarm/sync_status')
        d('battery_topic', '/{ns}/battery')
        d('failsafe_state_topic', '/{ns}/failsafe/state')
        d('failsafe_events_topic', '/failsafe/events')
        d('whycon_topic', '')
        d('whycon_raw_topic', '/whycode_node/markers')
        d('association_stats_topic', '/drone_association/stats')
        d('image_topic', '/overhead_cam/image')
        d('depth_topic', '/overhead_cam/depth_image')
        d('info_topic', '/overhead_cam/camera_info')
        d('use_depth', False)
        d('baro_ref_samples', 50)
        d('camera_height', 2.86)
        d('horizontal_fov', 1.21126)
        d('tof_ground_offset', 0.0)
        d('depth_min', 0.28)
        d('depth_max', 10.0)
        d('depth_is_radial', False)
        d('max_depth_dt', 0.02)
        d('max_v2e_latency_s', 1.0)
        d('detect_marker', False)
        d('dark_threshold', 60)
        d('min_blob_area_px', 30)
        d('save_frame_every_s', 5.0)
        d('record_raw', False)
        d('raw_every_n', 1)
        d('max_raw_frames', 300)
        d('imu_latency_every_n', 10)
        d('latency_summary_every_s', 10.0)
        p = self.get_parameter
        self.cam_h = float(p('camera_height').value)
        self.hfov = float(p('horizontal_fov').value)
        self.tof_offset = float(p('tof_ground_offset').value)
        self.depth_min = float(p('depth_min').value)
        self.depth_max = float(p('depth_max').value)
        self.depth_radial = bool(p('depth_is_radial').value)
        self.max_depth_dt = float(p('max_depth_dt').value)
        self.max_v2e_s = float(p('max_v2e_latency_s').value)
        self.use_depth = bool(p('use_depth').value)
        self.detect = bool(p('detect_marker').value) and cv2 is not None
        self.dark_thr = int(p('dark_threshold').value)
        self.min_area = int(p('min_blob_area_px').value)
        self.save_every = float(p('save_frame_every_s').value)
        self.baro_ref_n = int(p('baro_ref_samples').value)
        self.raw_every_n = max(1, int(p('raw_every_n').value))
        self.max_raw = int(p('max_raw_frames').value)
        self.imu_every = max(1, int(p('imu_latency_every_n').value))
        self.mode = str(p('mode').value).strip().lower()
        self.config_dirs = [c for c in p('config_dirs').value if c]
        self.namespaces = [n for n in p('drone_namespaces').value if n]

        out = p('output_dir').value
        if p('timestamp_subdir').value:
            if p('mode_subdir').value:
                out = os.path.join(out, self.mode)
            out = os.path.join(out, 'run_' + time.strftime('%Y%m%d_%H%M%S'))
        self.out_dir = out
        os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
        self._wall_start = time.time()
        self._lock = threading.RLock()
        if p('detect_marker').value and cv2 is None:
            self.get_logger().warn('cv2 not found: blob detection and PNG saving disabled')

        self._snapshot_configs()

        self._files, self._w = {}, {}
        self._open('latency', ['t_recv', 'drone', 'topic', 't_stamp', 'latency_ms',
                               'period_ms', 'n'])
        self._open('events', ['t_recv', 'drone', 'event', 'value'])
        self._open('camera_meta', ['t_recv', 't_stamp', 'latency_s', 'width', 'height',
                                   'encoding', 'step', 'is_bigendian', 'byte_offset',
                                   'byte_length', 'mean_gray', 'frame_id'])
        self._open('whycon_raw', ['t_recv', 't_stamp', 'latency_s', 'n_markers', 'id', 'u', 'v',
                                  'size_px', 'angle', 'px', 'py', 'pz', 'roll', 'pitch', 'yaw'])
        if self.use_depth:
            self._open('depth_meta', ['t_recv', 't_stamp', 'latency_s', 'width', 'height',
                                      'encoding', 'step', 'byte_offset', 'byte_length',
                                      'valid_frac', 'center_med_m', 'center_std_m',
                                      'corner_med_m', 'corner_std_m', 'corner_n'])
        if self.detect:
            self._open('detections', ['t_stamp', 'u_px', 'v_px', 'area_px', 'depth_m',
                                      'depth_dt_s', 'z_vision', 'z_tof', 'd_used', 'd_source',
                                      'x_w', 'y_w'])
        self.drones = {}
        self.has = {k: bool(p(k).value) for k in ('tof_topic', 'baro_topic', 'mag_topic',
                                                  'whycon_topic', 'target_topic',
                                                  'setpoint_topic', 'trajectory_ref_topic',
                                                  'battery_topic', 'msp_stats_topic',
                                                  'sync_state_topic', 'swarm_sync_topic',
                                                  'association_stats_topic')}
        if self.has['swarm_sync_topic']:
            self._open('swarm_sync', ['t_recv', 't_elapsed', 'gamma_mean', 'gamma_spread',
                                      'max_abs_alpha_bar', 'active_count', 'held'])
        if self.has['association_stats_topic']:
            self._open('association_stats', ['t_recv', 'n_raw', 'n_id_matched',
                                             'n_hungarian_matched', 'n_dup_conflicts',
                                             'n_unmatched'])
        for ns in self.namespaces:
            self.drones[ns] = DroneState()
            os.makedirs(os.path.join(out, ns), exist_ok=True)
            self._open('imu', ['t_recv', 't_stamp', 'ax', 'ay', 'az', 'gx', 'gy', 'gz',
                               'qx', 'qy', 'qz', 'qw'], ns)
            if self.has['tof_topic']:
                self._open('tof', ['t_recv', 't_stamp', 'range_raw', 'valid', 'roll', 'pitch',
                                   'height_corrected'], ns)
            if self.has['baro_topic']:
                self._open('baro', ['t_recv', 't_stamp', 'pressure_pa', 'height_rel_m'], ns)
            if self.has['mag_topic']:
                self._open('mag', ['t_recv', 't_stamp', 'mx', 'my', 'mz', 'norm_T'], ns)
            if self.has['battery_topic']:
                self._open('battery', ['t_recv', 't_stamp', 'voltage_v', 'percentage',
                                       'current_a', 'charge_ah'], ns)
            self._open('attitude', ['t_recv', 't_stamp', 'roll_deg', 'pitch_deg', 'yaw_deg'], ns)
            self._open('rc', ['t_recv', 'roll', 'pitch', 'yaw', 'throttle', 'aux4', 'cmd'], ns)
            self._open('control_debug', ['t_recv', 'int_x', 'int_y', 'int_z', 'err_x_body',
                                         'err_y_body', 'u_pitch', 'u_roll', 'dt_sim_s',
                                         'dt_wall_s', 'ff_active'], ns)
            if self.has['msp_stats_topic']:
                self._open('msp_stats', ['t_recv', 'rtt_ms', 'tx_count', 'rx_count',
                                         'drop_count', 'vbat_v', 'telemetry_age_s'], ns)
            if self.has['sync_state_topic']:
                self._open('sync_state', ['t_recv', 'gamma', 'gamma_dot', 'gamma_ddot',
                                          'alpha_bar', 'tau_s', 'rtt_ms'], ns)
            if self.has['whycon_topic']:
                self._open('whycon', ['t_recv', 't_stamp', 'latency_s', 'n_markers', 'id', 'u',
                                      'v', 'size_px', 'angle', 'px', 'py', 'pz', 'roll',
                                      'pitch', 'yaw'], ns)
            if self.has['target_topic']:
                self._open('target', ['t_recv', 't_stamp', 'x', 'y', 'z'], ns)
            if self.has['setpoint_topic']:
                self._open('setpoint', ['t_recv', 't_stamp', 'x', 'y', 'z', 'yaw_rad'], ns)
            if self.has['trajectory_ref_topic']:
                self._open('trajectory_ref', ['t_recv', 'x', 'y', 'z', 'vx', 'vy', 'vz',
                                              'ax', 'ay', 'az'], ns)
            self._open('estimate', ['t_recv', 't_stamp', 'x', 'y', 'z', 'vx', 'vy', 'vz',
                                    'bax', 'bay', 'baz', 'roll_rad', 'pitch_rad', 'yaw_rad',
                                    'std_x', 'std_y', 'std_z', 'std_yaw',
                                    'vision_ok', 'yaw_valid', 'yaw_world_aligned'], ns)

        self._raw_rgb = self._raw_depth = None
        if p('record_raw').value:
            self._raw_rgb = open(os.path.join(out, 'camera_frames.bin'), 'wb')
            if self.use_depth:
                self._raw_depth = open(os.path.join(out, 'depth_frames.bin'), 'wb')
        self._rgb_count = self._rgb_raw_count = 0
        self._depth_count = self._depth_raw_count = 0

        self.K = None
        self.D = None
        self.cam_size = None
        self.last_saved_rgb = self.last_saved_depth = 0.0
        self.latest_depth = None
        self.last_depth_info = (NAN, NAN)
        self.detect_fail = 0
        self._clock_warned = False
        self._zero_stamp_warned = set()
        self.trackers = {}
        self._image_recv = {}
        self._image_keys = deque(maxlen=120)

        self.cb_img = MutuallyExclusiveCallbackGroup()
        self.cb_depth = MutuallyExclusiveCallbackGroup()
        self.cb_fast = MutuallyExclusiveCallbackGroup()
        qos_img = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
        qos_fast = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=200)
        sub, g = self.create_subscription, self.cb_fast
        sub(Image, p('image_topic').value, self.on_image, qos_img, callback_group=self.cb_img)
        sub(CameraInfo, p('info_topic').value, self.on_info, qos_fast, callback_group=g)
        if self.use_depth:
            sub(Image, p('depth_topic').value, self.on_depth, qos_img,
                callback_group=self.cb_depth)
        if MarkerArray is not None:
            sub(MarkerArray, p('whycon_raw_topic').value, self.on_whycon_raw, qos_fast,
                callback_group=g)
        else:
            self.get_logger().warn('whycode_interfaces not found: WhyCode logging disabled')
        for ns in self.namespaces:
            def t(key):
                return p(key).value.format(ns=ns)
            sub(Imu, t('imu_topic'), partial(self.on_imu, ns), qos_fast, callback_group=g)
            if self.has['tof_topic']:
                sub(LaserScan, t('tof_topic'), partial(self.on_tof, ns), qos_fast,
                    callback_group=g)
            if self.has['baro_topic']:
                sub(FluidPressure, t('baro_topic'), partial(self.on_baro, ns), qos_fast,
                    callback_group=g)
            if self.has['mag_topic']:
                sub(MagneticField, t('mag_topic'), partial(self.on_mag, ns), qos_fast,
                    callback_group=g)
            if self.has['battery_topic']:
                sub(BatteryState, t('battery_topic'), partial(self.on_battery, ns), qos_fast,
                    callback_group=g)
            if p('failsafe_state_topic').value:
                sub(String, t('failsafe_state_topic'), partial(self.on_failsafe_state, ns),
                    qos_fast, callback_group=g)
            sub(Vector3Stamped, t('attitude_topic'), partial(self.on_attitude, ns), qos_fast,
                callback_group=g)
            sub(Odometry, t('estimate_topic'), partial(self.on_estimate, ns), qos_fast,
                callback_group=g)
            sub(Vector3Stamped, t('bias_topic'), partial(self.on_bias, ns), qos_fast,
                callback_group=g)
            sub(Bool, t('estimate_topic') + '/vision_ok', partial(self.on_vision, ns),
                qos_fast, callback_group=g)
            sub(Bool, t('estimate_topic') + '/yaw_valid', partial(self.on_yaw_valid, ns),
                qos_fast, callback_group=g)
            sub(Bool, t('estimate_topic') + '/yaw_world_aligned',
                partial(self.on_yaw_aligned, ns), qos_fast, callback_group=g)
            sub(String, f'/{ns}/flight_mode', partial(self.on_mode, ns), qos_fast,
                callback_group=g)
            sub(Int16MultiArray, t('rc_topic'), partial(self.on_rc, ns), qos_fast,
                callback_group=g)
            if self.has['target_topic']:
                sub(PoseStamped, t('target_topic'), partial(self.on_target, ns), qos_fast,
                    callback_group=g)
            if self.has['setpoint_topic']:
                sub(PoseStamped, t('setpoint_topic'), partial(self.on_setpoint, ns), qos_fast,
                    callback_group=g)
            if self.has['trajectory_ref_topic']:
                sub(MultiDOFJointTrajectoryPoint, t('trajectory_ref_topic'),
                    partial(self.on_trajectory_ref, ns), qos_fast, callback_group=g)
            sub(Float64MultiArray, t('debug_topic'), partial(self.on_control_debug, ns),
                qos_fast, callback_group=g)
            if self.has['msp_stats_topic']:
                sub(Float64MultiArray, t('msp_stats_topic'), partial(self.on_msp_stats, ns),
                    qos_fast, callback_group=g)
            if self.has['sync_state_topic']:
                sub(Float64MultiArray, t('sync_state_topic'), partial(self.on_sync_state, ns),
                    qos_fast, callback_group=g)
            if MarkerArray is not None and self.has['whycon_topic']:
                sub(MarkerArray, t('whycon_topic'), partial(self.on_whycon, ns), qos_fast,
                    callback_group=g)
        if self.has['swarm_sync_topic']:
            sub(Float64MultiArray, p('swarm_sync_topic').value, self.on_swarm_sync, qos_fast,
                callback_group=g)
        if self.has['association_stats_topic']:
            sub(Float64MultiArray, p('association_stats_topic').value, self.on_association_stats,
                qos_fast, callback_group=g)
        if p('failsafe_events_topic').value:
            sub(String, p('failsafe_events_topic').value, self.on_failsafe_event, 50,
                callback_group=g)
        self.create_timer(1.0, self.print_summary, callback_group=g)
        self.create_timer(float(p('latency_summary_every_s').value), self.write_summary,
                          callback_group=g)
        self._write_run_info(ended=False)
        self.get_logger().info(f'Logging to {os.path.abspath(out)} (mode={self.mode}, '
                               f'drones={self.namespaces})')

    def _snapshot_configs(self):
        for cdir in self.config_dirs:
            if not os.path.isdir(cdir):
                continue
            yamls = glob.glob(os.path.join(cdir, '**', '*.yaml'), recursive=True) + \
                glob.glob(os.path.join(cdir, '**', '*.yml'), recursive=True)
            dst_root = os.path.join(self.out_dir, 'config_snapshot', os.path.basename(cdir))
            for src in yamls:
                if 'calib_imgs' in src:
                    continue
                dst = os.path.join(dst_root, os.path.relpath(src, cdir))
                os.makedirs(os.path.dirname(dst), exist_ok=True)
                try:
                    shutil.copy2(src, dst)
                except OSError:
                    pass

    def _open(self, name, header, ns=''):
        path = os.path.join(self.out_dir, ns, f'{name}.csv')
        f = open(path, 'w', newline='')
        w = csv.writer(f)
        w.writerow(header)
        self._files[(ns, name)] = f
        self._w[(ns, name)] = w

    def row(self, name, values, ns=''):
        with self._lock:
            self._w[(ns, name)].writerow(values)

    @staticmethod
    def stamp_to_sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    @staticmethod
    def stamp_key(stamp):
        return stamp.sec * 1000000000 + stamp.nanosec

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def intrinsics(self, w, h):
        with self._lock:
            if self.K is not None:
                return self.K
        f = (w / 2.0) / math.tan(self.hfov / 2.0)
        return [f, f, w / 2.0, h / 2.0]

    def check_clock(self, latency):
        if latency is None:
            return
        with self._lock:
            if not self._clock_warned and abs(latency) > 1e4:
                self._clock_warned = True
                self.get_logger().warn(
                    'Header stamps and the ROS clock differ by hours: latency is meaningless. '
                    'Simulation: bridge /clock and set use_sim_time:=true. '
                    'Hardware: the camera driver must stamp frames with wall time.')

    def want_raw(self, count, raw_count):
        return count % self.raw_every_n == 0 and (self.max_raw <= 0 or raw_count < self.max_raw)

    def lat(self, ns, topic, t_recv, t_stamp=None, every=1):
        if t_stamp is not None and t_stamp <= 0.0:
            key = (ns, topic)
            with self._lock:
                if key not in self._zero_stamp_warned:
                    self._zero_stamp_warned.add(key)
                    self.get_logger().warn(
                        f'{ns or "shared"}:{topic} has zero header stamp; '
                        f'recording period only (latency skipped)')
            t_stamp = None
        latency = None if t_stamp is None else t_recv - t_stamp
        with self._lock:
            tr = self.trackers.get((ns, topic))
            if tr is None:
                tr = self.trackers[(ns, topic)] = LatencyTracker()
            period = tr.update(t_recv, latency)
            if tr.count % every == 0:
                self._w[('', 'latency')].writerow([
                    f'{t_recv:.6f}', ns, topic,
                    '' if t_stamp is None else f'{t_stamp:.6f}',
                    '' if latency is None else f'{1000.0 * latency:.3f}',
                    '' if math.isnan(period) else f'{1000.0 * period:.3f}', tr.count])
        return latency

    def on_info(self, msg: CameraInfo):
        with self._lock:
            if self.K is None and msg.k[0] != 0.0:
                k = msg.k
                self.K = [float(k[0]), float(k[4]), float(k[2]), float(k[5])]
                self.D = [float(x) for x in msg.d]
                self.cam_size = [int(msg.width), int(msg.height)]
                self.get_logger().info(
                    f'camera_info: fx={k[0]:.1f} fy={k[4]:.1f} cx={k[2]:.1f} cy={k[5]:.1f} '
                    f'size={msg.width}x{msg.height} dist={self.D}')
            elif msg.k[0] == 0.0:
                self.get_logger().warn('camera_info has K = 0: camera is NOT calibrated',
                                       throttle_duration_sec=10.0)

    def on_image(self, msg: Image):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.check_clock(self.lat('', 'image', t_recv, t_stamp))
        key = self.stamp_key(msg.header.stamp)
        with self._lock:
            if len(self._image_keys) == self._image_keys.maxlen:
                self._image_recv.pop(self._image_keys[0], None)
            self._image_keys.append(key)
            self._image_recv[key] = t_recv

        channels = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(msg.encoding)
        if channels is None:
            self.get_logger().warn(f'Unexpected image encoding {msg.encoding}',
                                   throttle_duration_sec=5.0)
            return
        if msg.step < msg.width * channels or len(msg.data) != msg.height * msg.step:
            self.get_logger().error(f'Invalid image layout: {msg.width}x{msg.height}, '
                                    f'step={msg.step}, data={len(msg.data)}')
            return

        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        img = np.ascontiguousarray(arr[:, :msg.width * channels])
        img = img.reshape(msg.height, msg.width, channels) if channels == 3 \
            else img.reshape(msg.height, msg.width)
        if channels == 1:
            gray = img
        elif cv2 is not None:
            gray = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8'
                                else cv2.COLOR_BGR2GRAY)
        else:
            gray = img[:, :, 1]
        mean_gray = float(gray.mean())

        byte_offset, byte_length = -1, 0
        save_png = False
        with self._lock:
            self._rgb_count += 1
            if self._raw_rgb is not None and self.want_raw(self._rgb_count, self._rgb_raw_count):
                byte_offset = self._raw_rgb.tell()
                self._raw_rgb.write(msg.data)
                byte_length = len(msg.data)
                self._rgb_raw_count += 1
            self._w[('', 'camera_meta')].writerow([
                f'{t_recv:.6f}', f'{t_stamp:.6f}',
                '' if t_stamp <= 0.0 else f'{t_recv - t_stamp:.6f}',
                msg.width, msg.height, msg.encoding, msg.step, msg.is_bigendian,
                byte_offset, byte_length, f'{mean_gray:.2f}', msg.header.frame_id])
            if cv2 is not None and self.save_every > 0 and \
                    (t_recv - self.last_saved_rgb) >= self.save_every:
                self.last_saved_rgb = t_recv
                save_png = True

        if self.detect:
            self.detect_marker(gray, msg.width, msg.height, t_stamp)
        if save_png:
            out = cv2.cvtColor(img, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else img
            cv2.imwrite(os.path.join(self.out_dir, 'frames', f'rgb_{t_stamp:.3f}.png'), out)

    def on_depth(self, msg: Image):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.check_clock(self.lat('', 'depth', t_recv, t_stamp))
        if msg.encoding == '32FC1':
            dt, scale = np.float32, 1.0
        elif msg.encoding == '16UC1':
            dt, scale = np.uint16, 0.001
        else:
            self.get_logger().warn(f'Unexpected depth encoding {msg.encoding}',
                                   throttle_duration_sec=5.0)
            return
        bpp = np.dtype(dt).itemsize
        if msg.step < msg.width * bpp or len(msg.data) != msg.height * msg.step:
            self.get_logger().error('Invalid depth layout')
            return

        raw = np.frombuffer(msg.data, dtype=dt).reshape(msg.height, msg.step // bpp)
        raw = raw[:, :msg.width]
        depth = raw.astype(np.float32) * scale
        if dt is np.uint16:
            depth[raw == 0] = np.nan
        depth[~np.isfinite(depth) | (depth < self.depth_min) | (depth > self.depth_max)] = np.nan
        h, w = depth.shape
        valid_frac = float(np.isfinite(depth).mean())
        c_med, c_std, _ = patch_stats(depth, h // 2 - 10, h // 2 + 11, w // 2 - 10, w // 2 + 11)
        k_med, k_std, k_n = patch_stats(depth, 20, 61, 20, 61)

        byte_offset, byte_length = -1, 0
        save_png = False
        with self._lock:
            self._depth_count += 1
            if self._raw_depth is not None and self.want_raw(self._depth_count,
                                                             self._depth_raw_count):
                byte_offset = self._raw_depth.tell()
                self._raw_depth.write(msg.data)
                byte_length = len(msg.data)
                self._depth_raw_count += 1
            self.latest_depth = (t_stamp, depth)
            self.last_depth_info = (valid_frac, k_med)
            self._w[('', 'depth_meta')].writerow([
                f'{t_recv:.6f}', f'{t_stamp:.6f}',
                '' if t_stamp <= 0.0 else f'{t_recv - t_stamp:.6f}',
                msg.width, msg.height, msg.encoding, msg.step, byte_offset, byte_length,
                f'{valid_frac:.4f}', f'{c_med:.4f}', f'{c_std:.5f}',
                f'{k_med:.4f}', f'{k_std:.5f}', k_n])
            if cv2 is not None and self.save_every > 0 and \
                    (t_recv - self.last_saved_depth) >= self.save_every:
                self.last_saved_depth = t_recv
                save_png = True

        if save_png:
            mm = np.clip(np.nan_to_num(depth, nan=0.0) * 1000.0, 0, 65535).astype(np.uint16)
            cv2.imwrite(os.path.join(self.out_dir, 'frames', f'depth_{t_stamp:.3f}.png'), mm)

    def depth_at(self, depth, u, v, fx, fy, cx, cy, r=2):
        ui, vi = int(round(u)), int(round(v))
        patch = depth[max(0, vi - r):vi + r + 1, max(0, ui - r):ui + r + 1]
        vals = patch[np.isfinite(patch)]
        if vals.size == 0:
            return NAN
        d = float(np.median(vals))
        if self.depth_radial:
            d /= math.sqrt(1.0 + ((u - cx) / fx) ** 2 + ((v - cy) / fy) ** 2)
        return d

    def detect_marker(self, gray, w, h, t_stamp):
        mask = (gray < self.dark_thr).astype(np.uint8)
        n, _, st, cen = cv2.connectedComponentsWithStats(mask, connectivity=8)
        if n <= 1:
            with self._lock:
                self.detect_fail += 1
            return
        idx = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        area = int(st[idx, cv2.CC_STAT_AREA])
        if area < self.min_area:
            with self._lock:
                self.detect_fail += 1
            return
        u, v = cen[idx]
        fx, fy, cx, cy = self.intrinsics(w, h)
        depth_m, depth_dt = NAN, NAN
        with self._lock:
            ld = self.latest_depth
            first = self.drones[self.namespaces[0]] if self.namespaces else None
            z_tof = first.last_height if first else None
        if ld is not None:
            depth_dt = abs(t_stamp - ld[0])
            if depth_dt <= self.max_depth_dt and ld[1].shape == (h, w):
                depth_m = self.depth_at(ld[1], u, v, fx, fy, cx, cy)
        if math.isfinite(depth_m):
            d, src = depth_m, 'depth'
        elif z_tof is not None:
            d, src = self.cam_h - z_tof, 'tof'
        else:
            d, src = self.cam_h, 'none'
        z_vision = self.cam_h - depth_m if math.isfinite(depth_m) else NAN
        x_w = (cy - v) * d / fy
        y_w = (cx - u) * d / fx
        self.row('detections', [
            f'{t_stamp:.6f}', f'{u:.2f}', f'{v:.2f}', area, f'{depth_m:.4f}',
            f'{depth_dt:.4f}', f'{z_vision:.4f}', f'{z_tof if z_tof is not None else NAN:.4f}',
            f'{d:.4f}', src, f'{x_w:.4f}', f'{y_w:.4f}'])

    def _marker_rows(self, name, ns, msg, t_recv, t_stamp):
        latency = '' if t_stamp <= 0.0 else f'{t_recv - t_stamp:.6f}'
        n = len(msg.markers)
        head = [f'{t_recv:.6f}', f'{t_stamp:.6f}', latency, n]
        with self._lock:
            w = self._w[(ns, name)]
            if n == 0:
                w.writerow(head + [-1] + [''] * 10)
                return
            for m in msg.markers:
                w.writerow(head + [
                    m.id, f'{m.u:.2f}', f'{m.v:.2f}', m.size, f'{m.angle:.4f}',
                    f'{m.position.position.x:.5f}', f'{m.position.position.y:.5f}',
                    f'{m.position.position.z:.5f}', f'{m.rotation.x:.4f}',
                    f'{m.rotation.y:.4f}', f'{m.rotation.z:.4f}'])

    def on_whycon_raw(self, msg):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat('', 'whycon_raw', t_recv, t_stamp)
        with self._lock:
            img_recv = self._image_recv.get(self.stamp_key(msg.header.stamp))
        if img_recv is not None:
            self.lat('', 'detector_proc', t_recv, img_recv)
        self._marker_rows('whycon_raw', '', msg, t_recv, t_stamp)
        if msg.markers and t_stamp > 0.0 and len(self.namespaces) == 1:
            with self._lock:
                st = self.drones[self.namespaces[0]]
                if not st.have_assoc_whycon:
                    st.last_whycon_stamp = t_stamp

    def on_whycon(self, ns, msg):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'whycon', t_recv, t_stamp)
        self._marker_rows('whycon', ns, msg, t_recv, t_stamp)
        with self._lock:
            st = self.drones[ns]
            st.have_assoc_whycon = True
            if msg.markers and t_stamp > 0.0:
                st.last_whycon_stamp = t_stamp

    def on_tof(self, ns, msg: LaserScan):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'tof', t_recv, t_stamp)
        r = msg.ranges[0] if len(msg.ranges) else NAN
        valid = math.isfinite(r) and msg.range_min <= r <= msg.range_max
        with self._lock:
            st = self.drones[ns]
            roll, pitch = st.roll, st.pitch
            h_corr = NAN
            if valid:
                h_corr = r * math.cos(roll) * math.cos(pitch) - self.tof_offset
                st.last_height = h_corr
            else:
                st.tof_invalid += 1
            self._w[(ns, 'tof')].writerow([
                f'{t_recv:.6f}', f'{t_stamp:.6f}', r, int(valid),
                f'{roll:.4f}', f'{pitch:.4f}', f'{h_corr:.4f}'])

    def on_imu(self, ns, msg: Imu):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'imu', t_recv, t_stamp, every=self.imu_every)
        q = msg.orientation
        ori_valid = (msg.orientation_covariance[0] >= 0.0 and
                     (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.5)
        a, g = msg.linear_acceleration, msg.angular_velocity
        with self._lock:
            if ori_valid:
                st = self.drones[ns]
                st.roll, st.pitch, _ = quat_to_euler(q.x, q.y, q.z, q.w)
                st.have_imu_orientation = True
            self._w[(ns, 'imu')].writerow([
                f'{t_recv:.6f}', f'{t_stamp:.6f}', a.x, a.y, a.z, g.x, g.y, g.z,
                q.x, q.y, q.z, q.w])

    def on_baro(self, ns, msg: FluidPressure):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'baro', t_recv, t_stamp)
        pa = msg.fluid_pressure
        h = NAN
        with self._lock:
            st = self.drones[ns]
            if st.baro_ref is None:
                st.baro_buf.append(pa)
                if len(st.baro_buf) >= self.baro_ref_n:
                    st.baro_ref = float(np.mean(st.baro_buf))
                    self.get_logger().info(
                        f'{ns}: baro ground reference = {st.baro_ref:.1f} Pa '
                        f'(std {np.std(st.baro_buf):.2f} Pa)')
            else:
                h = (st.baro_ref - pa) / (1.225 * 9.80665)
            self._w[(ns, 'baro')].writerow([
                f'{t_recv:.6f}', f'{t_stamp:.6f}', f'{pa:.3f}', f'{h:.4f}'])

    def on_mag(self, ns, msg: MagneticField):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'mag', t_recv, t_stamp)
        m = msg.magnetic_field
        self.row('mag', [f'{t_recv:.6f}', f'{t_stamp:.6f}', m.x, m.y, m.z,
                         math.sqrt(m.x ** 2 + m.y ** 2 + m.z ** 2)], ns)

    def on_attitude(self, ns, msg: Vector3Stamped):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'attitude', t_recv, t_stamp)
        v = msg.vector
        with self._lock:
            st = self.drones[ns]
            if not st.have_imu_orientation:
                st.roll = math.radians(v.x)
                st.pitch = math.radians(v.y)
            self._w[(ns, 'attitude')].writerow([
                f'{t_recv:.6f}', f'{t_stamp:.6f}',
                f'{v.x:.3f}', f'{v.y:.3f}', f'{v.z:.3f}'])

    def on_bias(self, ns, msg: Vector3Stamped):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'accel_bias', t_recv, t_stamp)
        v = msg.vector
        with self._lock:
            self.drones[ns].accel_bias = (float(v.x), float(v.y), float(v.z))

    def on_rc(self, ns, msg: Int16MultiArray):
        t_recv = self.now_s()
        self.lat(ns, 'rc_command', t_recv, None)
        vals = list(msg.data)[:6] + [''] * max(0, 6 - len(msg.data))
        self.row('rc', [f'{t_recv:.6f}'] + vals, ns)

    def on_target(self, ns, msg: PoseStamped):
        t_recv = self.now_s()
        self.lat(ns, 'target', t_recv, None)
        p = msg.pose.position
        self.row('target', [f'{t_recv:.6f}', f'{self.stamp_to_sec(msg.header.stamp):.6f}',
                            f'{p.x:.4f}', f'{p.y:.4f}', f'{p.z:.4f}'], ns)

    def on_setpoint(self, ns, msg: PoseStamped):
        t_recv = self.now_s()
        p, q = msg.pose.position, msg.pose.orientation
        yaw = quat_to_euler(q.x, q.y, q.z, q.w)[2] if (q.w or q.z) else NAN
        self.row('setpoint', [f'{t_recv:.6f}', f'{self.stamp_to_sec(msg.header.stamp):.6f}',
                              f'{p.x:.4f}', f'{p.y:.4f}', f'{p.z:.4f}', fmt_num(yaw, '.4f')], ns)

    def on_trajectory_ref(self, ns, msg: MultiDOFJointTrajectoryPoint):
        if not msg.transforms:
            return
        t_recv = self.now_s()
        self.lat(ns, 'trajectory_ref', t_recv, None)
        p = msg.transforms[0].translation
        v = msg.velocities[0].linear if msg.velocities else None
        a = msg.accelerations[0].linear if msg.accelerations else None
        vals = [p.x, p.y, p.z] + ([v.x, v.y, v.z] if v else [NAN] * 3) \
            + ([a.x, a.y, a.z] if a else [NAN] * 3)
        self.row('trajectory_ref', [f'{t_recv:.6f}'] + [fmt_num(x, '.5f') for x in vals], ns)

    def on_control_debug(self, ns, msg: Float64MultiArray):
        t_recv = self.now_s()
        self.lat(ns, 'control_debug', t_recv, None)
        vals = [f'{x:.5f}' for x in list(msg.data)[:10]]
        vals += [''] * max(0, 10 - len(vals))
        self.row('control_debug', [f'{t_recv:.6f}'] + vals, ns)

    def on_msp_stats(self, ns, msg: Float64MultiArray):
        t_recv = self.now_s()
        self.lat(ns, 'msp_stats', t_recv, None)
        vals = [fmt_num(float(x)) for x in list(msg.data)[:6]]
        vals += [''] * max(0, 6 - len(vals))
        self.row('msp_stats', [f'{t_recv:.6f}'] + vals, ns)

    def on_sync_state(self, ns, msg: Float64MultiArray):
        t_recv = self.now_s()
        self.lat(ns, 'sync_state', t_recv, None)
        vals = [fmt_num(float(x), '.5f') for x in list(msg.data)[:6]]
        vals += [''] * max(0, 6 - len(vals))
        self.row('sync_state', [f'{t_recv:.6f}'] + vals, ns)

    def on_swarm_sync(self, msg: Float64MultiArray):
        t_recv = self.now_s()
        self.lat('', 'swarm_sync', t_recv, None)
        vals = [fmt_num(float(x), '.5f') for x in list(msg.data)[:6]]
        vals += [''] * max(0, 6 - len(vals))
        self.row('swarm_sync', [f'{t_recv:.6f}'] + vals)

    def on_association_stats(self, msg: Float64MultiArray):
        t_recv = self.now_s()
        vals = [str(int(round(float(x)))) for x in list(msg.data)[:5]]
        vals += [''] * max(0, 5 - len(vals))
        self.row('association_stats', [f'{t_recv:.6f}'] + vals)

    def on_estimate(self, ns, msg: Odometry):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'estimate', t_recv, t_stamp)
        p, v, q = msg.pose.pose.position, msg.twist.twist.linear, msg.pose.pose.orientation
        roll, pitch, yaw = quat_to_euler(q.x, q.y, q.z, q.w)
        cov = msg.pose.covariance
        sx, sy, sz = cov_std(cov, 0), cov_std(cov, 7), cov_std(cov, 14)
        syaw = cov_std(cov, 35)
        v2e_stamp = None
        with self._lock:
            st = self.drones[ns]
            if st.last_whycon_stamp is not None:
                dt = t_recv - st.last_whycon_stamp
                if 0.0 <= dt <= self.max_v2e_s:
                    v2e_stamp = st.last_whycon_stamp
                st.last_whycon_stamp = None
            bax, bay, baz = st.accel_bias
            vis = '' if st.vision_ok is None else int(st.vision_ok)
            yv = '' if st.yaw_valid is None else int(st.yaw_valid)
            ya = '' if st.yaw_world_aligned is None else int(st.yaw_world_aligned)
            self._w[(ns, 'estimate')].writerow([
                f'{t_recv:.6f}', f'{t_stamp:.6f}',
                f'{p.x:.4f}', f'{p.y:.4f}', f'{p.z:.4f}',
                f'{v.x:.4f}', f'{v.y:.4f}', f'{v.z:.4f}',
                fmt_num(bax, '.5f'), fmt_num(bay, '.5f'), fmt_num(baz, '.5f'),
                f'{roll:.4f}', f'{pitch:.4f}', f'{yaw:.4f}',
                fmt_num(sx, '.4f'), fmt_num(sy, '.4f'), fmt_num(sz, '.4f'),
                fmt_num(syaw, '.4f'), vis, yv, ya])
        if v2e_stamp is not None:
            self.lat(ns, 'vision_to_estimate', t_recv, v2e_stamp)

    def on_battery(self, ns, msg: BatteryState):
        t_recv = self.now_s()
        t_stamp = self.stamp_to_sec(msg.header.stamp)
        self.lat(ns, 'battery', t_recv, t_stamp)
        self.row('battery', [f'{t_recv:.6f}', f'{t_stamp:.6f}', fmt_num(msg.voltage, '.3f'),
                             fmt_num(msg.percentage, '.3f'), fmt_num(msg.current, '.3f'),
                             fmt_num(msg.charge, '.3f')], ns)

    def on_failsafe_state(self, ns, msg: String):
        with self._lock:
            st = self.drones[ns]
            if getattr(st, 'failsafe', None) != msg.data:
                self._w[('', 'events')].writerow([
                    f'{self.now_s():.6f}', ns, 'failsafe_state', msg.data])
            st.failsafe = msg.data

    def on_failsafe_event(self, msg: String):
        self.row('events', [f'{self.now_s():.6f}', '', 'failsafe', msg.data])

    def _log_bool_event(self, ns, attr, event_name, value):
        with self._lock:
            st = self.drones[ns]
            prev = getattr(st, attr)
            if prev is None or prev != value:
                self._w[('', 'events')].writerow([
                    f'{self.now_s():.6f}', ns, event_name, int(value)])
            setattr(st, attr, value)

    def on_vision(self, ns, msg: Bool):
        self._log_bool_event(ns, 'vision_ok', 'vision_ok', bool(msg.data))

    def on_yaw_valid(self, ns, msg: Bool):
        self._log_bool_event(ns, 'yaw_valid', 'yaw_valid', bool(msg.data))

    def on_yaw_aligned(self, ns, msg: Bool):
        self._log_bool_event(ns, 'yaw_world_aligned', 'yaw_world_aligned', bool(msg.data))

    def on_mode(self, ns, msg: String):
        with self._lock:
            st = self.drones[ns]
            if st.mode != msg.data:
                self._w[('', 'events')].writerow([
                    f'{self.now_s():.6f}', ns, 'flight_mode', msg.data])
            st.mode = msg.data

    def write_summary(self):
        with self._lock:
            rows = []
            for (ns, topic), tr in sorted(self.trackers.items()):
                s = tr.summary()
                rows.append([ns or 'shared', topic] + [fmt_stat(s[k])
                                                       for k in SUMMARY_HEADER[2:]])
        path = os.path.join(self.out_dir, 'latency_summary.csv')
        with open(path + '.tmp', 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(SUMMARY_HEADER)
            w.writerows(rows)
        os.replace(path + '.tmp', path)

    def _write_run_info(self, ended):
        with self._lock:
            info = {
                'mode': self.mode,
                'git_commit': get_git_commit(),
                'drones': self.namespaces,
                'use_sim_time': bool(self.get_parameter('use_sim_time').value),
                'wall_start': time.strftime('%Y-%m-%d %H:%M:%S',
                                            time.localtime(self._wall_start)),
                'wall_end': time.strftime('%Y-%m-%d %H:%M:%S') if ended else None,
                'camera_resolution': self.cam_size,
                'camera_info_K': self.K,
                'camera_info_D': self.D,
                'use_depth': self.use_depth,
            }
        with open(os.path.join(self.out_dir, 'run_info.json'), 'w') as fh:
            json.dump(info, fh, indent=2)

    def print_summary(self):
        with self._lock:
            def lat(ns, topic):
                tr = self.trackers.get((ns, topic))
                return (tr.hz(), tr.mean_ms()) if tr else (0.0, NAN)
            ns0 = self.namespaces[0] if self.namespaces else ''
            img, wc = lat('', 'image'), lat('', 'whycon_raw')
            est, v2e = lat(ns0, 'estimate'), lat(ns0, 'vision_to_estimate')
            imu, tof = lat(ns0, 'imu'), lat(ns0, 'tof')
            for f in self._files.values():
                f.flush()
        self.get_logger().info(
            f'image {img[0]:4.1f}Hz {img[1]:6.1f}ms | whycon {wc[0]:4.1f}Hz {wc[1]:6.1f}ms | '
            f'est {est[0]:4.1f}Hz {est[1]:6.1f}ms | cam->est {v2e[1]:6.1f}ms | '
            f'imu {imu[0]:5.1f}Hz' + (f' | tof {tof[0]:4.1f}Hz' if self.has['tof_topic'] else ''))

    def destroy_node(self):
        try:
            self.write_summary()
            self._write_run_info(ended=True)
        finally:
            with self._lock:
                for f in (self._raw_rgb, self._raw_depth):
                    if f is not None:
                        f.flush()
                        f.close()
                for f in self._files.values():
                    f.flush()
                    f.close()
            super().destroy_node()


def main():
    rclpy.init()
    node = SensorLogger()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
        except ValueError:
            pass
        executor.shutdown(timeout_sec=1.0)
        node.print_summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
