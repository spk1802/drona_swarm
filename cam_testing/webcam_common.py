import glob
import os
import re
import subprocess
import time

import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
PARAMS_FILE = os.path.join(HERE, 'webcam_params.yaml')
INTRINSICS_FILE = os.path.join(HERE, 'webcam_intrinsics.yaml')
FRAME_ID = 'webcam_color_optical_frame'

DEFAULTS = {
    'device': 'auto', 'width': 1280, 'height': 720, 'fps': 30.0, 'fourcc': 'MJPG',
    'autofocus': False, 'focus': 0, 'auto_exposure': True, 'exposure_ms': 10.0, 'dynamic_framerate': False,
    'gain': -1, 'brightness': -1, 'contrast': -1, 'sharpness': -1, 'saturation': -1,
    'white_balance_auto': False, 'white_balance_temp': 4600, 'power_line_hz': 50,
    'backlight_compensation': 0, 'zoom': -1,
}


def _read(path, default=''):
    try:
        with open(path) as fh:
            return fh.read().strip()
    except OSError:
        return default


def list_cameras(sys_root='/sys/class/video4linux', dev_root='/dev'):
    out = []
    nodes = glob.glob(os.path.join(sys_root, 'video*'))
    for d in sorted(nodes, key=lambda p: int(re.sub(r'\D', '', os.path.basename(p)) or 0)):
        usb = os.path.realpath(os.path.join(d, 'device'))
        for _ in range(4):
            if os.path.isfile(os.path.join(usb, 'idVendor')):
                break
            usb = os.path.dirname(usb)
        name = _read(os.path.join(d, 'name'))
        vid = _read(os.path.join(usb, 'idVendor'))
        out.append({
            'node': os.path.join(dev_root, os.path.basename(d)),
            'name': name,
            'index': int(_read(os.path.join(d, 'index'), '0') or 0),
            'vid': vid, 'pid': _read(os.path.join(usb, 'idProduct')),
            'removable': _read(os.path.join(usb, 'removable'), 'unknown'),
            'realsense': vid == '8086' or 'realsense' in name.lower(),
            'present': os.path.exists(os.path.join(dev_root, os.path.basename(d))),
        })
    return out


def describe(cams):
    if not cams:
        return '  (no video devices)'
    rows = []
    for c in cams:
        kind = ('RealSense' if c['realsense'] else 'built-in' if c['removable'] == 'fixed' else 'external')
        rows.append(f"  {c['node']:<13} {c['vid'] or '----'}:{c['pid'] or '----'}  {kind:<9} "
                    f"{'capture ' if c['index'] == 0 else 'metadata'}  "
                    f"{'' if c['present'] else '[no /dev node: run attach_video.sh] '}{c['name']}")
    return '\n'.join(rows)


def find_webcam(selector='auto', cams=None):
    cams = list_cameras() if cams is None else cams
    selector = str(selector or 'auto').strip()
    capture = [c for c in cams if c['index'] == 0]
    if selector.startswith('/dev/'):
        match = [c for c in cams if c['node'] == selector]
        if not match:
            raise RuntimeError(f'{selector} is not a video device on this PC:\n{describe(cams)}')
    elif selector.lower() == 'auto':
        match = [c for c in capture if c['vid'] and not c['realsense'] and c['removable'] != 'fixed']
        if len(match) > 1:
            outside = [c for c in match if 'integrated' not in c['name'].lower()]
            match = outside or match
    elif re.fullmatch(r'[0-9a-fA-F]{4}:[0-9a-fA-F]{4}', selector):
        match = [c for c in capture if f"{c['vid']}:{c['pid']}".lower() == selector.lower()]
    else:
        match = [c for c in capture if selector.lower() in c['name'].lower()]
    if not match:
        raise RuntimeError(f"no webcam found for device '{selector}'. Plug it in, run `bash scripts/attach_video.sh` "
                           f'on the host, then check:\n{describe(cams)}\n(the built-in camera is only used if you name '
                           'it, e.g. device:=/dev/video0)')
    if len(match) > 1:
        raise RuntimeError(f"more than one camera matches '{selector}'. Set `device` in webcam_params.yaml to one of "
                           f'these (the USB id vvvv:pppp survives replugging):\n{describe(match)}')
    if not match[0]['present']:
        raise RuntimeError(f"{match[0]['node']} ({match[0]['name']}) is plugged in but has no /dev node in the "
                           'container: run `bash scripts/attach_video.sh` on the host.')
    return match[0]


def _v4l2(dev, *args):
    try:
        return subprocess.run(['v4l2-ctl', '-d', dev, *args], capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return None


def list_controls(dev):
    r = _v4l2(dev, '--list-ctrls')
    out = {}
    if r is None or r.returncode != 0:
        return out
    for line in r.stdout.splitlines():
        m = re.match(r'\s*(\w+)\s+0x[0-9a-f]+\s+\((\w+)\)\s*:(.*)', line)
        if m:
            lo, hi = re.search(r'min=(-?\d+)', m.group(3)), re.search(r'max=(-?\d+)', m.group(3))
            out[m.group(1)] = (int(lo.group(1)) if lo else 0, int(hi.group(1)) if hi else 1)
    return out


_ALIASES = {
    'power_line': ('power_line_frequency',),
    'autofocus': ('focus_automatic_continuous', 'focus_auto'),
    'focus': ('focus_absolute',),
    'auto_exposure': ('auto_exposure', 'exposure_auto'),
    'exposure': ('exposure_time_absolute', 'exposure_absolute'),
    'dynamic_framerate': ('exposure_dynamic_framerate', 'exposure_auto_priority'),
    'wb_auto': ('white_balance_automatic', 'white_balance_temperature_auto'),
    'wb_temp': ('white_balance_temperature',),
    'backlight': ('backlight_compensation',),
    'zoom': ('zoom_absolute',),
}


def read_control(dev, key):
    for name in _ALIASES.get(key, (key,)):
        r = _v4l2(dev, '--get-ctrl', name)
        if r is not None and r.returncode == 0:
            m = re.search(rf'{name}:\s*(-?\d+)', r.stdout)
            if m:
                return int(m.group(1))
    return None


def apply_controls(dev, c):
    have = list_controls(dev)
    if not have:
        return ['all (v4l2-ctl not available or the device has no controls)']
    bad = []

    def put(key, value):
        name = next((n for n in _ALIASES.get(key, (key,)) if n in have), None)
        if name is None:
            bad.append(f'{key} (not offered by this camera)')
            return
        lo, hi = have[name]
        value = max(lo, min(hi, int(round(value))))
        r = _v4l2(dev, '-c', f'{name}={value}')
        if r is None or r.returncode != 0:
            bad.append(name)

    if 'power_line_hz' in c:
        put('power_line', {0: 0, 50: 1, 60: 2}.get(int(c['power_line_hz']), 1))
    if 'autofocus' in c:
        put('autofocus', 1 if c['autofocus'] else 0)
        if not c['autofocus'] and c.get('focus', -1) >= 0:
            put('focus', c['focus'])
    if 'auto_exposure' in c:
        put('auto_exposure', 3 if c['auto_exposure'] else 1)
        if not c['auto_exposure'] and c.get('exposure_ms', -1) > 0:
            put('exposure', c['exposure_ms'] * 10)
    if 'dynamic_framerate' in c:
        put('dynamic_framerate', 1 if c['dynamic_framerate'] else 0)
    if 'white_balance_auto' in c:
        put('wb_auto', 1 if c['white_balance_auto'] else 0)
        if not c['white_balance_auto'] and c.get('white_balance_temp', -1) > 0:
            put('wb_temp', c['white_balance_temp'])
    for key, target in (('gain', 'gain'), ('brightness', 'brightness'), ('contrast', 'contrast'),
                        ('sharpness', 'sharpness'), ('saturation', 'saturation'),
                        ('backlight_compensation', 'backlight'), ('zoom', 'zoom')):
        if c.get(key, -1) >= 0:
            put(target, c[key])
    return bad


def mjpg_modes(dev):
    r = _v4l2(dev, '--list-formats-ext')
    modes, mjpg, size = {}, False, None
    if r is None or r.returncode != 0:
        return modes
    for line in r.stdout.splitlines():
        if re.match(r'\s*\[\d+\]:', line):
            mjpg = 'MJPG' in line
        m = re.search(r'Size: Discrete (\d+x\d+)', line)
        if m:
            size = m.group(1)
        m = re.search(r'\(([\d.]+) fps\)', line)
        if m and mjpg and size:
            modes[size] = max(modes.get(size, 0.0), float(m.group(1)))
    return modes


def load_params(path=PARAMS_FILE):
    out = dict(DEFAULTS)
    if path and os.path.isfile(path):
        with open(path) as fh:
            data = yaml.safe_load(fh) or {}
        for key in ('/**', '/webcam_camera', 'webcam_camera'):
            out.update((data.get(key) or {}).get('ros__parameters') or {})
    return out


def parse_profile(text):
    nums = re.findall(r'\d+(?:\.\d+)?', str(text or ''))
    if not nums:
        return None
    if len(nums) != 3:
        raise RuntimeError(f"color_profile must be 'width,height,fps', got '{text}'")
    return int(nums[0]), int(nums[1]), float(nums[2])


def intrinsics_file(width, height):
    if (int(width), int(height)) == (1280, 720):
        return INTRINSICS_FILE
    return os.path.join(HERE, f'webcam_intrinsics_{int(width)}x{int(height)}.yaml')


def load_intrinsics(path=INTRINSICS_FILE):
    if not path or not os.path.isfile(path):
        return None
    with open(path) as fh:
        c = yaml.safe_load(fh)
    return {'width': int(c['image_width']), 'height': int(c['image_height']),
            'K': [float(v) for v in c['camera_matrix']['data']],
            'D': [float(v) for v in c['distortion_coefficients']['data']]}


class Capture:

    def __init__(self, source, width, height, fps, fourcc='MJPG'):
        import cv2
        self.cv2 = cv2
        self.source, self.fps = source, float(fps)
        self.is_device = str(source).startswith('/dev/')
        self.cap = (cv2.VideoCapture(source, cv2.CAP_V4L2) if self.is_device else cv2.VideoCapture(source))
        if not self.cap.isOpened():
            raise RuntimeError(f'cannot open {source} (in use by another program? only one can own the camera)')
        if self.is_device:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            self.cap.set(cv2.CAP_PROP_FPS, fps)
        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        if (w, h) != (int(width), int(height)):
            self.cap.release()
            modes = ', '.join(f'{k}@{v:.0f}' for k, v in mjpg_modes(source).items()) if self.is_device else ''
            raise RuntimeError(f'{source} gives {w}x{h}, not {width}x{height}.'
                               + (f' MJPG modes of this camera: {modes}' if modes else ''))
        self._next = time.monotonic()

    def read(self):
        if not self.is_device:
            self._next = max(self._next + 1.0 / self.fps, time.monotonic())
            time.sleep(max(0.0, self._next - time.monotonic()))
            ok, frame = self.cap.read()
            if not ok:
                self.cap.set(self.cv2.CAP_PROP_POS_FRAMES, 0)
                ok, frame = self.cap.read()
            return ok, frame, None
        ok, frame = self.cap.read()
        stamp = None
        if ok:
            t = self.cap.get(self.cv2.CAP_PROP_POS_MSEC) / 1000.0
            if 0.0 <= time.monotonic() - t < 0.5:
                stamp = t
        return ok, frame, stamp

    def release(self):
        self.cap.release()
