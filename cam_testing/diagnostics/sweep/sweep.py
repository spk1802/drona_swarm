#!/usr/bin/env python3
"""Sweep camera settings for ONE physical marker setup and log detection quality + latency per setting.

Run inside the container, with nothing else using the camera (stop whycon_detect.launch.py first):

  python3 sweep.py --setup plain_8cm  --diameter 0.08 --markers 4 --no-id
  python3 sweep.py --setup gear_6cm   --diameter 0.06 --markers 4 --id-bits 5 --ids 1,2,3,4

Per setting it starts the camera + whycode_node (sweep_stack.launch.py), waits for the first frame, warms up
(auto exposure settles), measures for --seconds, stops everything and appends one row to sweep_results.csv.
Do one setup at a time (markers at the same place, same lighting, nothing moving), then run analyse.py.

  --grid quick   ~10 settings (a few min)      --grid full   everything below (~30+ settings)
  --only ir      only settings whose name contains 'ir'      (e.g. 'color_1280', 'ir_848x480@90')
  --list         print the settings and exit
"""
import argparse
import csv
import os
import signal
import statistics as st
import subprocess
import sys
import time
from collections import Counter

HERE = os.path.dirname(os.path.realpath(__file__))
LAUNCH = os.path.join(HERE, 'sweep_stack.launch.py')
OUT = os.path.join(HERE, 'sweep_results.csv')
FIELDS = ['time', 'setup', 'gear', 'diameter_cm', 'distance_m', 'markers', 'name', 'stream', 'width', 'height',
          'req_fps', 'exposure', 'status', 'fps', 'frames', 'results', 'matched', 'interval_p95', 'interval_max',
          'A_mean', 'A_p95', 'B_mean', 'B_p95', 'E_mean', 'E_p95', 'drop_pct', 'found', 'recall', 'spurious',
          'ids_ok', 'ids_seen', 'size_px', 'jit_z_mm', 'jit_xy_mm', 'cpu_pct', 'fx', 'notes']

PROFILES_FULL = [
    ('color', 1920, 1080, 30), ('color', 1280, 720, 30), ('color', 960, 540, 60), ('color', 848, 480, 60),
    ('color', 640, 480, 60), ('color', 640, 360, 60), ('color', 424, 240, 60),
    ('ir', 1280, 720, 30), ('ir', 848, 480, 90), ('ir', 848, 480, 60), ('ir', 848, 480, 30),
    ('ir', 640, 480, 90), ('ir', 640, 360, 90), ('ir', 424, 240, 90),
]
PROFILES_QUICK = [
    ('color', 1920, 1080, 30), ('color', 1280, 720, 30), ('color', 848, 480, 60), ('color', 640, 480, 60),
    ('ir', 1280, 720, 30), ('ir', 848, 480, 90), ('ir', 640, 480, 90),
]
EXPOSURES = {'color': [-1, 50, 100], 'ir': [-1, 2000, 4000]}
EXPOSURES_QUICK = {'color': [-1, 50], 'ir': [-1, 4000]}


def configs(grid):
    profs, exps = (PROFILES_QUICK, EXPOSURES_QUICK) if grid == 'quick' else (PROFILES_FULL, EXPOSURES)
    out = []
    for s, w, h, f in profs:
        for e in exps[s]:
            if grid == 'quick' and e != -1 and (w, h) not in ((1280, 720), (848, 480)):
                continue
            out.append(dict(name=f"{s}_{w}x{h}@{f}_{'auto' if e < 0 else 'exp' + str(e)}",
                            stream=s, w=w, h=h, fps=f, exposure=e))
    return out


def cpu_of(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            p = f.read().rsplit(')', 1)[1].split()
        return (int(p[11]) + int(p[12])) / os.sysconf('SC_CLK_TCK')
    except OSError:
        return None


def find_pid(name):
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                with open(f'/proc/{d}/cmdline', 'rb') as f:
                    if name.encode() in f.read():
                        return int(d)
            except OSError:
                pass
    return None


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p / 100 * len(v)))] if v else float('nan')


def sd(v):
    return st.pstdev(v) if len(v) > 1 else 0.0


def measure(cfg, a):
    """Returns a metrics dict, or raises RuntimeError('no frames')."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from whycode_interfaces.msg import MarkerArray

    topic = ('/camera/camera/color/image_raw' if cfg['stream'] == 'color'
             else '/camera/camera/infra1/image_rect_raw')
    info_topic = topic.rsplit('/', 1)[0] + '/camera_info'

    class N(Node):
        def __init__(self):
            super().__init__('sweep_probe')
            self.rx = {}
            self.on = False
            self.reset()
            self.fx = None
            self.create_subscription(Image, topic, self.img, qos_profile_sensor_data)
            self.create_subscription(MarkerArray, '/whycode_node/markers', self.mk, 10)
            self.create_subscription(CameraInfo, info_topic, self.ci, qos_profile_sensor_data)
            self.n_img_total = 0

        def reset(self):
            self.A, self.B, self.E, self.dt = [], [], [], []
            self.n_img = self.n_res = 0
            self.last = None
            self.clusters = []

        def now(self):
            return self.get_clock().now().nanoseconds

        def ci(self, m):
            self.fx = m.k[0]

        def img(self, m):
            t = self.now()
            s = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            self.n_img_total += 1
            self.rx[s] = t
            if len(self.rx) > 300:
                self.rx.pop(next(iter(self.rx)))
            if not self.on:
                return
            self.n_img += 1
            self.A.append((t - s) / 1e6)
            if self.last is not None:
                self.dt.append((s - self.last) / 1e6)
            self.last = s

        def mk(self, m):
            t = self.now()
            s = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
            if not self.on:
                return
            self.n_res += 1
            rx = self.rx.get(s)
            if rx is not None:
                self.B.append((t - rx) / 1e6)
                self.E.append((t - s) / 1e6)
            for k in m.markers:
                for c in self.clusters:
                    if (c['u'] - k.u) ** 2 + (c['v'] - k.v) ** 2 <= (a.radius * cfg['w'] / 1280) ** 2:
                        break
                else:
                    c = {'u': k.u, 'v': k.v, 'rows': []}
                    self.clusters.append(c)
                p = k.position.position
                c['rows'].append((k.id, k.u, k.v, p.x, p.y, p.z, k.size))
                n = len(c['rows'])
                c['u'] += (k.u - c['u']) / n
                c['v'] += (k.v - c['v']) / n

    rclpy.init()
    n = N()
    try:
        t0 = time.time()
        while time.time() - t0 < a.start_timeout and n.n_img_total < 5:
            rclpy.spin_once(n, timeout_sec=0.1)
        if n.n_img_total < 5:
            raise RuntimeError('no frames')
        cfg['notes'] = apply_params(cfg)
        t0 = time.time()
        while time.time() - t0 < a.warmup:
            rclpy.spin_once(n, timeout_sec=0.05)
        pid = find_pid('whycode_node')
        c0, w0 = (cpu_of(pid) if pid else None), time.time()
        n.reset()
        n.on = True
        t0 = time.time()
        while time.time() - t0 < a.seconds:
            rclpy.spin_once(n, timeout_sec=0.05)
        n.on = False
        dur = time.time() - t0
        c1 = cpu_of(pid) if pid else None
        cpu = 100 * (c1 - c0) / (time.time() - w0) if c0 is not None and c1 is not None else float('nan')
    finally:
        n.destroy_node()
        rclpy.shutdown()

    N_exp = a.markers
    top = sorted(n.clusters, key=lambda c: -len(c['rows']))[:N_exp]
    rest = sorted(n.clusters, key=lambda c: -len(c['rows']))[N_exp:]
    frames = max(1, n.n_img)
    det_top = sum(len(c['rows']) for c in top)
    recall = det_top / (N_exp * frames)
    all_present = sum(1 for c in top if len(c['rows']) >= 0.5 * frames)
    spurious = sum(len(c['rows']) for c in rest) / frames
    ids_ok = float('nan')
    maj = []
    if a.id_mode:
        correct = 0
        for c in top:
            cnt = Counter(r[0] for r in c['rows'])
            m_id, m_n = cnt.most_common(1)[0]
            maj.append(m_id)
            correct += m_n
        ids_ok = correct / det_top if det_top else 0.0
        if a.ids and sorted(maj) != sorted(a.ids):
            ids_ok = min(ids_ok, 0.0)
    rows = [r for c in top for r in c['rows']]
    zs = [sd([r[5] for r in c['rows']]) * 1000 for c in top if len(c['rows']) > 2]
    xys = [(sd([r[3] for r in c['rows']]) + sd([r[4] for r in c['rows']])) * 500 for c in top if len(c['rows']) > 2]
    return dict(
        fps=n.n_img / dur, frames=n.n_img, results=n.n_res, matched=len(n.E),
        interval_p95=pct(n.dt, 95), interval_max=max(n.dt) if n.dt else float('nan'),
        A_mean=st.mean(n.A) if n.A else float('nan'), A_p95=pct(n.A, 95),
        B_mean=st.mean(n.B) if n.B else float('nan'), B_p95=pct(n.B, 95),
        E_mean=st.mean(n.E) if n.E else float('nan'), E_p95=pct(n.E, 95),
        drop_pct=100 * (1 - len(n.E) / frames),
        found=all_present, recall=recall, spurious=spurious, ids_ok=ids_ok,
        ids_seen=' '.join(map(str, sorted(maj))),
        size_px=st.mean(r[6] for r in rows) if rows else 0.0,
        jit_z_mm=st.mean(zs) if zs else float('nan'), jit_xy_mm=st.mean(xys) if xys else float('nan'),
        cpu_pct=cpu, fx=n.fx if n.fx else float('nan'),
    )


def set_param(name, value):
    r = subprocess.run(['ros2', 'param', 'set', '/camera/camera', name, str(value)],
                       capture_output=True, text=True, timeout=20)
    return r.returncode == 0 and 'Set parameter successful' in r.stdout


def apply_params(cfg):
    """Driver settings that have no launch argument. Returns a short note about anything that did not apply."""
    notes = []
    if not set_param('depth_module.emitter_enabled', 0) and cfg['stream'] == 'ir':
        notes.append('emitter?')
    if cfg['stream'] == 'color':
        if cfg['exposure'] >= 0 and not set_param('rgb_camera.exposure', cfg['exposure']):
            notes.append('exposure?')
        if cfg['exposure'] < 0:
            set_param('rgb_camera.auto_exposure_priority', 0)
    return ' '.join(notes)


def stop(proc):
    if proc.poll() is None:
        for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(wait)
                break
            except subprocess.TimeoutExpired:
                pass


def run_one(cfg, a):
    cmd = ['ros2', 'launch', LAUNCH, f"stream:={cfg['stream']}", f"profile:={cfg['w']},{cfg['h']},{cfg['fps']}",
           f"exposure:={cfg['exposure']}", f"id_bits:={a.id_bits}", f"num_markers:={a.markers}",
           f"identify:={'true' if a.id_mode else 'false'}", f'circle_diameter:={a.diameter}',
           f'min_size:={a.min_size}']
    log = open(os.path.join(HERE, 'sweep_last_launch.log'), 'w')
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        return measure(cfg, a)
    finally:
        stop(proc)
        time.sleep(a.cooldown)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--setup', help='label, e.g. gear_6cm (required unless --list)')
    p.add_argument('--diameter', type=float, help='black ring outer diameter in metres, e.g. 0.06')
    p.add_argument('--markers', type=int, default=4, help='markers physically in view')
    p.add_argument('--no-id', action='store_true', help='plain WhyCon (no gear): identification off')
    p.add_argument('--id-bits', type=int, default=5, help='gear markers: bits used in whycon_gen')
    p.add_argument('--ids', default='', help='gear markers: ids you expect, e.g. 1,2,3,4')
    p.add_argument('--distance', type=float, default=3.0, help='camera to marker, metres (logged only)')
    p.add_argument('--grid', choices=['quick', 'full'], default='quick')
    p.add_argument('--only', default='', help='substring filter on the setting name')
    p.add_argument('--seconds', type=float, default=15)
    p.add_argument('--warmup', type=float, default=4)
    p.add_argument('--start-timeout', type=float, default=25)
    p.add_argument('--cooldown', type=float, default=3)
    p.add_argument('--radius', type=float, default=25, help='px at 1280 wide: same-marker clustering radius')
    p.add_argument('--min-size', type=int, default=30, help='WhyCon min_size (px area); low so it never hides a weak detection')
    p.add_argument('--list', action='store_true')
    a = p.parse_args()
    cf = [c for c in configs(a.grid) if a.only in c['name']]
    if a.list:
        for c in cf:
            print(c['name'])
        print(f'{len(cf)} settings, about {len(cf) * (a.seconds + a.warmup + a.cooldown + 8) / 60:.0f} min')
        return
    if not a.setup or not a.diameter:
        p.error('--setup and --diameter are required')
    a.id_mode = not a.no_id
    if find_pid('realsense2_camera_node') or find_pid('whycode_node'):
        p.error('a camera/whycode node is already running (another launch file?). Stop it first.')
    a.ids = [int(x) for x in a.ids.split(',') if x]
    if a.id_mode and a.ids and len(a.ids) != a.markers:
        p.error('--ids must list as many ids as --markers')
    new = not os.path.exists(OUT) or os.path.getsize(OUT) == 0
    print(f'{len(cf)} settings for setup "{a.setup}" ({a.markers} markers, '
          f'{"identify, %d-bit" % a.id_bits if a.id_mode else "plain"}). Do not touch the camera or markers.\n')
    with open(OUT, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=FIELDS, restval='')
        if new:
            w.writeheader()
        for i, c in enumerate(cf, 1):
            print(f'[{i}/{len(cf)}] {c["name"]} ...', end=' ', flush=True)
            res = None
            for attempt in (1, 2):
                try:
                    res = run_one(c, a)
                    break
                except RuntimeError as e:
                    if attempt == 2:
                        print(f'FAILED ({e})')
            row = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'), setup=a.setup, gear=int(a.id_mode),
                       diameter_cm=a.diameter * 100, distance_m=a.distance, markers=a.markers, name=c['name'],
                       stream=c['stream'], width=c['w'], height=c['h'], req_fps=c['fps'],
                       exposure=c['exposure'], status='ok' if res else 'no_frames',
                       notes=c.get('notes', ''))
            row.update(res or {})
            w.writerow(row)
            f.flush()
            if res:
                print(f"{res['fps']:.0f} fps  recall {100 * res['recall']:.0f}%  "
                      + (f"id {100 * res['ids_ok']:.0f}%  " if a.id_mode else '')
                      + f"size {res['size_px']:.0f}px  e2e {res['E_mean']:.0f} ms  cpu {res['cpu_pct']:.0f}%"
                      + (f"  [{c['notes']}]" if c.get('notes') else ''))
    print(f'\nSaved to {OUT}. Next setup, or: python3 {os.path.join(HERE, "analyse.py")}')


if __name__ == '__main__':
    main()
