#!/usr/bin/env python3
import csv
import hashlib
import json
import math
import os
import queue
import subprocess
import sys
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, Int16MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

try:
    from whycode_interfaces.msg import MarkerArray
except ImportError:
    MarkerArray = None

NAN = float('nan')
GLOBAL_COLS = ['t', 't_wall', 't_sim', 'part', 'phase', 'sigma', 't_L', 'mode',
               'cbf_active', 'cbf_pairs', 'min_neighbor_dist', 'qp_time_ms', 'cbf_slack']
DRONE_COLS = ['ref_x', 'ref_y', 'ref_z', 'sp_x', 'sp_y', 'sp_z', 'est_x', 'est_y', 'est_z',
              'est_vx', 'est_vy', 'est_vz', 'gt_x', 'gt_y', 'gt_z', 'meas_x', 'meas_y', 'meas_z',
              'vision_ok', 'vision_age', 'cam_latency', 'cmd_vx', 'cmd_vy', 'cmd_vz', 'cmd_pitch', 'cmd_roll',
              'rc_roll', 'rc_pitch', 'rc_yaw', 'rc_throttle', 'rc_aux4', 'att_roll', 'att_pitch', 'att_yaw',
              'vbat', 'current_a', 'mah_drawn', 'mah_remain', 'soc', 'bat_warn', 'msp_rtt', 'msp_drops', 'mode']
EVENT_COLS = ['t_wall', 't', 'drone', 'event', 'detail']
WAVE_PHASES = {0: 'HOLD', 1: 'TASK', 2: 'DONE'}
FORMATION_PHASES = {0: 'LIFT', 1: 'ASSEMBLE', 2: 'HOLD'}
STATUS_FRESH_S = 0.5


def columns(names):
    return GLOBAL_COLS + [f'{ns}_{c}' for ns in names for c in DRONE_COLS]


def fmt(col, v):
    if v is None:
        return 'nan'
    if isinstance(v, str):
        return v.replace(',', ';').replace('\n', ' ') or 'none'
    if isinstance(v, bool):
        return '1' if v else '0'
    v = float(v)
    if math.isnan(v):
        return 'nan'
    if col == 't_wall':
        return f'{v:.3f}'
    if col in ('t', 't_sim'):
        return f'{v:.4f}'
    return f'{v:.6g}'


def sha256(path):
    try:
        with open(path, 'rb') as fh:
            return hashlib.sha256(fh.read()).hexdigest()
    except OSError:
        return None


class Drone:
    def __init__(self):
        self.v = {c: NAN for c in DRONE_COLS}
        self.v['mode'] = 'none'
        self.meas = None
        self.meas_valid_t = None
        self.vision = None
        self.vision_lost_t = None
        self.have_traj_ref = False


class RunLogger(Node):
    def __init__(self):
        super().__init__('run_logger')
        g = lambda k, d: self.declare_parameter(k, d).value  # noqa: E731
        self.names = [str(s).strip('/') for s in g('drones', ['']) if str(s).strip('/')]
        if not self.names:
            raise RuntimeError('run_logger: drones:= is empty')
        self.rate = float(g('rate', 50.0))
        out_dir = str(g('out_dir', ''))
        if not out_dir:
            out_dir = os.path.join(str(g('log_dir', '/ws/src/logs/flights')),
                                   str(g('run_name', '')) or time.strftime('%Y%m%d-%H%M%S_run'))
        self.out_dir = out_dir
        os.makedirs(out_dir, exist_ok=True)
        self.is_sim = bool(g('is_sim', False))
        self.legacy_csv = str(g('legacy_csv', ''))
        self.report = bool(g('report', True))
        self.marker_ids = [int(x) for x in g('marker_ids', [-1])]
        meas_topic = str(g('meas_topic', '/{ns}/whycon/markers'))
        self.frame = {k: g(k, d) for k, d in (
            ('whycon_frame', 'arena'), ('arena_offset_x', 0.0), ('arena_offset_y', 0.0), ('arena_swap_xy', True),
            ('arena_sign_x', 1.0), ('arena_sign_y', -1.0), ('arena_sign_z', 1.0),
            ('camera_height', 3.0), ('camera_x', 0.0), ('camera_y', 0.0))}
        wave_topics = list(g('wave_status_topics', ['/task1_wave/status', '/task2_wave/status']))
        formation_topics = list(g('formation_status_topics', ['/vf_cbf_formation/status', '/swarm_formation/status']))
        event_topics = list(g('event_topics', ['/vf_cbf_formation/events', '/swarm_formation/events',
                                               '/task1_wave/events', '/task2_wave/events', '/swarm_guard/events']))
        self.meta_params = {k: g(k, d) for k, d in (
            ('run_args_file', ''), ('params_file', ''), ('overrides', ''), ('drones_file', ''), ('pnp_calib', ''),
            ('intrinsics_file', ''), ('arena_size_x', NAN), ('arena_size_y', NAN), ('targets', [NAN]),
            ('meta', ''), ('repo', ''))}

        self.d = {ns: Drone() for ns in self.names}
        self.wave = None
        self.wave_state = None
        self.formation = None
        self.formation_label = 'none'
        self.last_part = None
        self.last_row_t = None
        self.t0 = None
        self.rows = self.dropped = 0
        self.q = queue.Queue(maxsize=20000)
        self.closed = False

        fast = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)
        for i, ns in enumerate(self.names):
            s = self.d[ns]
            self.create_subscription(Odometry, f'/{ns}/state_estimate', lambda m, s=s: self._est(s, m), fast)
            self.create_subscription(Odometry, f'/{ns}/ground_truth/odom', lambda m, s=s: self._xyz(s, 'gt', m.pose.pose.position), fast)
            self.create_subscription(MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref', lambda m, s=s: self._ref(s, m), fast)
            self.create_subscription(PoseStamped, f'/{ns}/setpoint', lambda m, s=s: self._sp(s, m), fast)
            self.create_subscription(Bool, f'/{ns}/state_estimate/vision_ok', lambda m, ns=ns: self._vision(ns, m.data), fast)
            self.create_subscription(String, f'/{ns}/flight_mode', lambda m, ns=ns: self._mode(ns, m.data), rel)
            self.create_subscription(Int16MultiArray, f'/{ns}/rc_command', lambda m, s=s: self._rc(s, m), fast)
            self.create_subscription(Vector3Stamped, f'/{ns}/magis_attitude_deg', lambda m, s=s: self._att(s, m), fast)
            self.create_subscription(Float64MultiArray, f'/{ns}/smc_debug', lambda m, s=s: self._smc(s, m), fast)
            self.create_subscription(Float64MultiArray, f'/{ns}/battery', lambda m, ns=ns: self._battery(ns, m), fast)
            self.create_subscription(Float64MultiArray, f'/{ns}/msp_stats', lambda m, s=s: self._msp(s, m), fast)
            self.create_subscription(String, f'/{ns}/events', lambda m, ns=ns: self._event_msg(ns, m.data), rel)
        if MarkerArray is not None:
            topics = {}
            for i, ns in enumerate(self.names):
                topics.setdefault(meas_topic.format(ns=ns), []).append(i)
            for topic, idx in topics.items():
                self.create_subscription(MarkerArray, topic, lambda m, idx=idx: self._markers(idx, m), fast)
        for topic in wave_topics:
            self.create_subscription(Float64MultiArray, topic, lambda m: self._status('wave', m), fast)
        for topic in formation_topics:
            self.create_subscription(Float64MultiArray, topic, lambda m: self._status('formation', m), fast)
        for topic in event_topics:
            self.create_subscription(String, topic, lambda m, topic=topic: self._event_msg(topic.split('/')[1], m.data), rel)

        self.cols = columns(self.names)
        self.writer = threading.Thread(target=self._writer, daemon=True)
        self.writer.start()
        self._write_meta(final=False)
        self.create_timer(1.0 / self.rate, self._tick)
        self.event('logger', 'logger_start', f'{len(self.names)} drones {self.names}, {self.rate:g} Hz, '
                   + ('sim' if self.is_sim else 'hardware'))
        self.get_logger().info(f'run_logger: {self.names} -> {out_dir}/run.csv ({self.rate:g} Hz)')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def t_rel(self):
        return self.now() - self.t0 if self.t0 is not None else 0.0

    @staticmethod
    def _xyz(s, key, p):
        s.v[f'{key}_x'], s.v[f'{key}_y'], s.v[f'{key}_z'] = p.x, p.y, p.z

    def _est(self, s, m):
        self._xyz(s, 'est', m.pose.pose.position)
        v = m.twist.twist.linear
        s.v['est_vx'], s.v['est_vy'], s.v['est_vz'] = v.x, v.y, v.z

    def _ref(self, s, m):
        if m.transforms:
            s.have_traj_ref = True
            self._xyz(s, 'ref', m.transforms[0].translation)

    def _sp(self, s, m):
        self._xyz(s, 'sp', m.pose.position)
        if not s.have_traj_ref:
            self._xyz(s, 'ref', m.pose.position)

    def _rc(self, s, m):
        d = list(m.data)
        for k, i in (('rc_roll', 0), ('rc_pitch', 1), ('rc_yaw', 2), ('rc_throttle', 3), ('rc_aux4', 4)):
            s.v[k] = float(d[i]) if len(d) > i else NAN

    def _att(self, s, m):
        s.v['att_roll'], s.v['att_pitch'], s.v['att_yaw'] = m.vector.x, m.vector.y, m.vector.z

    def _smc(self, s, m):
        d = list(m.data)
        for k, i in (('cmd_vx', 3), ('cmd_vy', 4), ('cmd_vz', 5), ('cmd_pitch', 9), ('cmd_roll', 10)):
            s.v[k] = float(d[i]) if len(d) > i else NAN

    def _battery(self, ns, m):
        s, d = self.d[ns], list(m.data) + [NAN] * 6
        warn_before = s.v['bat_warn']
        for k, i in (('vbat', 0), ('current_a', 1), ('mah_drawn', 2), ('mah_remain', 3), ('soc', 4), ('bat_warn', 5)):
            s.v[k] = float(d[i])
        if s.v['bat_warn'] != warn_before and not (math.isnan(s.v['bat_warn']) and math.isnan(warn_before)) \
                and s.v['bat_warn'] > 0:
            self.event(ns, 'battery_warn', f"level {s.v['bat_warn']:g}, {s.v['vbat']:.2f} V, SoC {s.v['soc']:g} %")

    def _msp(self, s, m):
        d = list(m.data)
        s.v['msp_rtt'] = float(d[0]) if len(d) > 0 else NAN
        s.v['msp_drops'] = float(d[3]) if len(d) > 3 else NAN

    def _markers(self, idx, m):
        now = self.now()
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for i in idx:
            ns, want = self.names[i], self.marker_ids[i] if i < len(self.marker_ids) else -1
            mk = next((x for x in m.markers if want < 0 or x.id == want), None)
            if mk is None or (want < 0 and len(idx) > 1):
                continue
            s = self.d[ns]
            s.meas = (*self._to_world(mk.position.position), now, stamp)
            s.meas_valid_t = now

    def _to_world(self, p):
        f = self.frame
        if f['whycon_frame'] == 'arena':
            ax, ay = p.x + f['arena_offset_x'], p.y + f['arena_offset_y']
            if f['arena_swap_xy']:
                ax, ay = ay, ax
            return f['arena_sign_x'] * ax, f['arena_sign_y'] * ay, f['arena_sign_z'] * p.z
        return f['camera_x'] + p.z, f['camera_y'] + p.y, f['camera_height'] - p.x

    def _vision(self, ns, ok):
        s, now = self.d[ns], self.now()
        s.v['vision_ok'] = 1.0 if ok else 0.0
        if s.vision is not None and ok != s.vision:
            if not ok:
                s.vision_lost_t = now
                self.event(ns, 'vision_lost', '')
            elif s.vision_lost_t is None:
                self.event(ns, 'vision_first_fix', '')
            else:
                self.event(ns, 'vision_regained', f'after {now - s.vision_lost_t:.2f} s')
        s.vision = ok

    def _mode(self, ns, mode):
        s = self.d[ns]
        if mode != s.v['mode'] and s.v['mode'] != 'none' and self.count_publishers(f'/{ns}/events') == 0:
            self.event(ns, 'mode', f"{s.v['mode']} -> {mode}")
        s.v['mode'] = mode

    def _status(self, kind, m):
        if kind == 'wave':
            self.wave = (self.now(), list(m.data))
        else:
            self.formation = (self.now(), list(m.data))

    def _event_msg(self, source, data):
        ev, _, detail = str(data).partition('|')
        if source.endswith('_formation') and ev == 'phase' and '->' in detail:
            self.formation_label = detail.split('->')[-1].split(' at ')[0].strip() or 'none'
        if source.endswith('_wave') and ev == 'state' and '->' in detail:
            self.wave_state = detail.split('->')[-1].strip()
        self.event(source, ev, detail)

    def event(self, drone, ev, detail):
        self._put('event', [time.time(), self.t_rel(), drone, ev, detail])

    def _put(self, kind, row):
        try:
            self.q.put_nowait((kind, row))
        except queue.Full:
            self.dropped += 1

    def _part_phase(self, now):
        sigma = t_l = NAN
        cbf = [NAN, NAN, NAN]
        if self.formation and now - self.formation[0] <= STATUS_FRESH_S:
            st = self.formation[1] + [NAN] * 9
            cbf = [1.0 if st[2] > 0 else 0.0, st[2], st[4]]
        if self.wave and now - self.wave[0] <= STATUS_FRESH_S:
            st = self.wave[1] + [NAN] * 7
            return 'wave', WAVE_PHASES.get(int(st[0]), str(st[0])), st[2], st[1], cbf
        if self.wave_state in ('POST',):
            return 'wave', 'POST', sigma, t_l, cbf
        if self.formation and now - self.formation[0] <= STATUS_FRESH_S:
            st = self.formation[1] + [NAN] * 9
            label = FORMATION_PHASES.get(int(st[0])) if not math.isnan(st[0]) else None
            return 'formation', label or self.formation_label, sigma, t_l, cbf
        return 'none', 'none', sigma, t_l, cbf

    def _tick(self):
        now = self.now()
        if self.t0 is None:
            self.t0 = now
        part, phase, sigma, t_l, cbf = self._part_phase(now)
        if part != self.last_part:
            prev = self.last_part or 'none'
            if prev != part:
                self.event('logger', 'part', f'{prev} -> {part}')
            self.last_part = part
        modes = sorted({self.d[ns].v['mode'] for ns in self.names})
        xy = [(self.d[ns].v['est_x'], self.d[ns].v['est_y']) for ns in self.names]
        dmin = NAN
        if len(xy) > 1:
            ds = [math.hypot(a[0] - b[0], a[1] - b[1]) for i, a in enumerate(xy) for b in xy[i + 1:]]
            ds = [x for x in ds if not math.isnan(x)]
            dmin = min(ds) if ds else NAN
        row = [now - self.t0, time.time(), now if self.is_sim else NAN, part, phase, sigma, t_l, '/'.join(modes),
               cbf[0], cbf[1], dmin, cbf[2], NAN]
        for ns in self.names:
            s = self.d[ns]
            fresh = s.meas is not None and (self.last_row_t is None or s.meas[3] > self.last_row_t)
            if fresh:
                s.v['meas_x'], s.v['meas_y'], s.v['meas_z'] = s.meas[:3]
                s.v['cam_latency'] = s.meas[3] - s.meas[4]
            else:
                s.v['meas_x'] = s.v['meas_y'] = s.v['meas_z'] = NAN
            s.v['vision_age'] = now - s.meas_valid_t if s.meas_valid_t is not None else NAN
            row += [s.v[c] for c in DRONE_COLS]
        self.last_row_t = now
        self._put('row', row)

    def _writer(self):
        run_f = open(os.path.join(self.out_dir, 'run.csv'), 'w', newline='')
        ev_f = open(os.path.join(self.out_dir, 'events.csv'), 'w', newline='')
        run_w, ev_w = csv.writer(run_f), csv.writer(ev_f)
        run_w.writerow(self.cols)
        ev_w.writerow(EVENT_COLS)
        run_f.flush()
        ev_f.flush()
        leg_f = leg_w = None
        leg_t0 = None
        if self.legacy_csv:
            sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
            from drona_controller.formation.flight_csv import header
            os.makedirs(os.path.dirname(self.legacy_csv) or '.', exist_ok=True)
            leg_f = open(self.legacy_csv, 'w', newline='')
            leg_w = csv.writer(leg_f)
            leg_w.writerow(header(self.names))
            leg_f.flush()
        files = [f for f in (run_f, ev_f, leg_f) if f]
        last_sync = time.monotonic()
        nc = len(GLOBAL_COLS)
        while True:
            item = self.q.get()
            if item is None:
                break
            kind, row = item
            try:
                if kind == 'row':
                    run_w.writerow([fmt(c, v) for c, v in zip(self.cols, row)])
                    run_f.flush()
                    self.rows += 1
                    if leg_w is not None and row[3] in ('formation', 'wave'):
                        t_clock = row[2] if self.is_sim else row[1]
                        leg_t0 = t_clock if leg_t0 is None else leg_t0
                        out = [f'{t_clock - leg_t0:.3f}', f'{t_clock:.3f}', row[3], row[4],
                               '' if math.isnan(row[5]) else f'{row[5]:.4f}', '' if math.isnan(row[6]) else f'{row[6]:.3f}']
                        for i in range(len(self.names)):
                            base = nc + i * len(DRONE_COLS)
                            for key in ('ref', 'gt', 'est'):
                                j = base + DRONE_COLS.index(f'{key}_x')
                                out += ['nan' if math.isnan(v) else f'{v:.4f}' for v in row[j:j + 3]]
                        leg_w.writerow(out)
                        leg_f.flush()
                else:
                    ev_w.writerow([fmt(c, v) for c, v in zip(EVENT_COLS, row)])
                    ev_f.flush()
            except Exception as e:
                print(f'run_logger: write error {e}', file=sys.stderr)
            if time.monotonic() - last_sync > 1.0:
                for f in files:
                    try:
                        os.fsync(f.fileno())
                    except OSError:
                        pass
                last_sync = time.monotonic()
        for f in files:
            try:
                f.flush()
                os.fsync(f.fileno())
            except OSError:
                pass
            f.close()

    def _git(self):
        repo = self.meta_params['repo'] or os.path.dirname(os.path.realpath(__file__))
        info = self._git_cli(repo)
        return info if info else self._git_files(repo)

    @staticmethod
    def _git_cli(repo):
        try:
            top = subprocess.run(['git', '-C', repo, 'rev-parse', '--show-toplevel'], capture_output=True,
                                 text=True, timeout=5).stdout.strip()
            if not top:
                return None
            run = lambda *a: subprocess.run(['git', '-C', top, *a], capture_output=True, text=True, timeout=5).stdout.strip()  # noqa: E731
            return {'commit': run('rev-parse', 'HEAD'), 'branch': run('rev-parse', '--abbrev-ref', 'HEAD'),
                    'dirty': bool(run('status', '--porcelain', '--untracked-files=no'))}
        except (OSError, subprocess.SubprocessError):
            return None

    @staticmethod
    def _git_files(repo):
        d = repo
        while d and d != os.path.dirname(d):
            g = os.path.join(d, '.git')
            if os.path.isdir(g):
                try:
                    head = open(os.path.join(g, 'HEAD')).read().strip()
                    if not head.startswith('ref: '):
                        return {'commit': head, 'branch': 'HEAD', 'dirty': None}
                    ref = head[5:]
                    p = os.path.join(g, ref)
                    commit = open(p).read().strip() if os.path.isfile(p) else next(
                        (ln.split()[0] for ln in open(os.path.join(g, 'packed-refs')) if ln.strip().endswith(ref)), None)
                    return {'commit': commit, 'branch': ref.split('/', 2)[-1], 'dirty': None}
                except OSError:
                    return None
            d = os.path.dirname(d)
        return None

    def _write_meta(self, final):
        mp = self.meta_params
        meta = {'started': time.strftime('%Y-%m-%d %H:%M:%S'), 'sim': self.is_sim, 'drones': self.names,
                'rate_hz': self.rate, 'ros_distro': os.environ.get('ROS_DISTRO', ''), 'git': self._git(),
                'frame': 'origin arena centre, +X image top, +Y image left, +Z up', 'schema': 'LOGGING.md',
                'meas_frame': self.frame, 'marker_ids': self.marker_ids,
                'arena': {'size_x': mp['arena_size_x'], 'size_y': mp['arena_size_y'],
                          'offset_x': self.frame['arena_offset_x'], 'offset_y': self.frame['arena_offset_y']}}
        tg = list(mp['targets'])
        if len(tg) >= 3 * len(self.names):
            meta['targets'] = {ns: tg[3 * i:3 * i + 3] for i, ns in enumerate(self.names)}
            if len(self.names) == 1:
                meta['takeoff_point'], meta['waypoints'], meta['target_z'] = tg[:3], [tg[:3]], tg[2]
        if mp['meta']:
            meta['launch'] = mp['meta']
        if mp['run_args_file'] and os.path.isfile(mp['run_args_file']):
            with open(mp['run_args_file']) as fh:
                meta['launch_args'] = yaml.safe_load(fh)
        if mp['params_file'] and os.path.isfile(mp['params_file']):
            with open(mp['params_file']) as fh:
                p = yaml.safe_load(fh) or {}
            meta['controller'] = {'params_file': mp['params_file'], 'sha256': sha256(mp['params_file']),
                                  'params': {k: v.get('ros__parameters', v) if isinstance(v, dict) else v
                                             for k, v in p.items()} if isinstance(p, dict) else p}
        if mp['overrides']:
            try:
                meta.setdefault('controller', {})['launch_overrides'] = json.loads(mp['overrides'])
            except ValueError:
                meta.setdefault('controller', {})['launch_overrides'] = mp['overrides']
        if mp['drones_file'] and os.path.isfile(mp['drones_file']):
            with open(mp['drones_file']) as fh:
                df = yaml.safe_load(fh) or {}
            meta['drone_config'] = {d['name']: {k: v for k, v in d.items() if k != 'ap_ssid'}
                                    for d in df.get('drones', []) if d.get('name') in self.names}
        meta['calibration'] = {k: {'path': mp[k], 'sha256': sha256(mp[k])} for k in ('pnp_calib', 'intrinsics_file')
                               if mp[k]}
        if final:
            meta.update(ended=time.strftime('%Y-%m-%d %H:%M:%S'), rows=self.rows, dropped=self.dropped)
        path = os.path.join(self.out_dir, 'meta.json')
        with open(path + '.tmp', 'w') as fh:
            json.dump(meta, fh, indent=2, default=str)
        os.replace(path + '.tmp', path)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.event('logger', 'logger_stop', f'{self.rows} rows')
        self.q.put(None)
        self.writer.join(timeout=10.0)
        self._write_meta(final=True)
        if self.report and len(self.names) == 1:
            try:
                from drona_controller.tools.flight_report import report
                report(self.out_dir)
            except Exception as e:
                print(f'run_logger: flight_report failed: {e}', file=sys.stderr)


def main(args=None):
    rclpy.init(args=args)
    node = RunLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
