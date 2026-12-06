#!/usr/bin/env python3
"""Record the RealSense at a low rate: colour frames, depth aligned to colour, intrinsics, extrinsics,
per-frame metadata and the driver's settings. For looking at flights afterwards, not for control.

Needs the camera running with depth on. Either:
    ros2 launch cam_testing realsense_record.launch.py                  # camera + this recorder, no flight
    ros2 launch drona_controller hw_single_task1.launch.py drone:=pluto_4 video:=true   # during a flight
or, with a camera already up (hw_whycode.launch.py depth:=true):
    ros2 run cam_testing realsense_recorder.py --fps 10
    ros2 run cam_testing realsense_recorder.py --fps 5 --duration 60 --out-dir /ws/src/drona_swarm/logs/recordings

Stop with Ctrl+C: the videos are closed properly and everything written so far stays readable.
Nothing is resized: every file keeps the camera's own resolution; only the encoding compresses.

Output folder (default logs/recordings/rs_<date>_<time>/):
    color.mp4                 colour, H.264 (--crf, default 23: visually lossless-ish; lower = better, bigger)
    depth.mkv                 depth aligned to the colour image, LOSSLESS 16-bit FFV1, millimetres (0 = no depth)
    depth_preview.mp4         colourised depth, H.264, only for watching
    frames.csv                frame index (= video frame number), colour / depth stamps, gap, wall time, depth valid %
    camera_info_color.yaml    colour intrinsics (K, D, P, size); the aligned depth uses the same
    camera_info_depth.yaml    the depth sensor's own intrinsics (unaligned)
    extrinsics_depth_to_color.yaml   rotation + translation from the depth to the colour sensor
    metadata.jsonl            the driver's per-frame metadata (exposure, gain, frame counter, ...) for saved frames
    device.yaml               camera name, serial, firmware, USB type
    camera_params.yaml        every parameter of the camera node (profiles, filters, emitter, depth units)
    summary.json              what was recorded, achieved rate, frames without depth, dropped frames

Single frames back out of the videos (for analysis), e.g. frames 100..200:
    ros2 run cam_testing realsense_recorder.py --extract logs/recordings/rs_<time> --first 100 --last 200
    -> <folder>/frames/color/000100.png, <folder>/frames/depth/000100.png (16-bit mm, exact)
--color-frames also keeps every colour frame as a jpg next to the video while recording.
"""
import argparse
import csv
import datetime
import json
import os
import queue
import subprocess
import threading
import time
from collections import deque
from glob import glob

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

try:
    from realsense2_camera_msgs.msg import Extrinsics, Metadata
    from realsense2_camera_msgs.srv import DeviceInfo
except ImportError:
    Extrinsics = Metadata = DeviceInfo = None

_WS_SRC = next((p for p in ('/ws/src/drona_swarm', '/ws/src')
                if os.path.isdir(os.path.join(p, 'cam_testing'))), '/ws/src')
CAM = '/camera/camera'


def _info_dict(msg):
    fl = lambda v: [float(x) for x in v]  # noqa: E731  (numpy / array values -> plain floats for yaml)
    return {'frame_id': msg.header.frame_id, 'width': int(msg.width), 'height': int(msg.height),
            'distortion_model': msg.distortion_model, 'd': fl(msg.d), 'k': fl(msg.k),
            'r': fl(msg.r), 'p': fl(msg.p),
            'fx': float(msg.k[0]), 'fy': float(msg.k[4]), 'cx': float(msg.k[2]), 'cy': float(msg.k[5])}


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class FFmpegWriter:
    """Raw frames on stdin -> one compressed file at the frame's own size (no scaling)."""

    def __init__(self, path, w, h, fps, pix_in, codec_args):
        self.w, self.h = w, h
        cmd = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', pix_in,
               '-s', f'{w}x{h}', '-r', f'{fps:g}', '-i', '-', *codec_args, path]
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    def write(self, frame):
        self.p.stdin.write(np.ascontiguousarray(frame).tobytes())

    def close(self):
        try:
            self.p.stdin.close()
        except BrokenPipeError:
            pass
        self.p.wait(timeout=60)


def h264(crf):
    return ['-c:v', 'libx264', '-preset', 'veryfast', '-crf', str(crf), '-pix_fmt', 'yuv420p',
            '-movflags', '+faststart']


FFV1_16 = ['-c:v', 'ffv1', '-level', '3', '-pix_fmt', 'gray16le', '-g', '1', '-slicecrc', '1']


class Recorder(Node):
    def __init__(self, a):
        super().__init__('realsense_recorder')
        self.a = a
        self.period = 1.0 / a.fps
        self.out = a.out_dir
        os.makedirs(self.out, exist_ok=True)
        if a.color_frames:
            os.makedirs(os.path.join(self.out, 'color'), exist_ok=True)
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.depths = deque(maxlen=30)
        self.colors = deque(maxlen=30)
        self.next_t = None
        self.idx = 0
        self.saved = self.no_depth = self.dropped = self.skipped = 0
        self.miss_since = None
        self.first_t = self.last_t = None
        self.infos = {}
        self.meta_latest = {}
        self.q = queue.Queue(maxsize=60)
        self.csv_f = open(os.path.join(self.out, 'frames.csv'), 'w', newline='')
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(['idx', 'color_stamp', 'depth_stamp', 'depth_gap_ms', 'wall_time', 'depth_valid_pct'])
        self.meta_f = open(os.path.join(self.out, 'metadata.jsonl'), 'w')
        self.vid = self.dvid = self.prev = None
        self.writer = threading.Thread(target=self._write_loop, daemon=True)
        self.writer.start()

        sd = qos_profile_sensor_data
        self.create_subscription(Image, a.color_topic, self._color, sd)
        self.create_subscription(Image, a.depth_topic, self._depth, sd)
        for key, topic in (('color', f'{CAM}/color/camera_info'),
                           ('aligned_depth', f'{CAM}/aligned_depth_to_color/camera_info'),
                           ('depth', f'{CAM}/depth/camera_info')):
            self.create_subscription(CameraInfo, topic, lambda m, k=key: self._info(k, m), sd)
        if Extrinsics is not None:
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(Extrinsics, f'{CAM}/extrinsics/depth_to_color', self._extr, latched)
            for key in ('color', 'depth', 'aligned_depth_to_color'):
                self.create_subscription(Metadata, f'{CAM}/{key}/metadata',
                                         lambda m, k=key: self._meta(k, m), sd)
        self.create_timer(0.05, self._flush_pending)
        self.create_timer(1.0, self._status)
        self.t_start = time.time()
        self.dev_cli = self.create_client(DeviceInfo, f'{CAM}/device_info') if DeviceInfo is not None else None
        threading.Thread(target=self._dump_device, daemon=True).start()
        self.get_logger().info(f'recording {a.color_topic} + {a.depth_topic} at {a.fps:g} fps -> {self.out}')

    def _info(self, key, msg):
        if key in self.infos:
            return
        try:
            self.infos[key] = _info_dict(msg)
            name = {'color': 'camera_info_color.yaml', 'depth': 'camera_info_depth.yaml',
                    'aligned_depth': 'camera_info_aligned_depth.yaml'}[key]
            with open(os.path.join(self.out, name), 'w') as f:
                yaml.safe_dump(self.infos[key], f, sort_keys=False)
        except Exception as e:
            self.get_logger().error(f'camera_info {key}: {e}')

    def _extr(self, msg):
        with open(os.path.join(self.out, 'extrinsics_depth_to_color.yaml'), 'w') as f:
            yaml.safe_dump({'rotation_row_major': [float(v) for v in msg.rotation],
                            'translation_m': [float(v) for v in msg.translation]}, f, sort_keys=False)

    def _meta(self, key, msg):
        self.meta_latest[key] = msg.json_data

    def _depth(self, msg):
        with self.lock:
            self.depths.append(msg)
        self._flush_pending()

    def _color(self, msg):
        with self.lock:
            self.colors.append((msg, time.time(), dict(self.meta_latest)))
        self._flush_pending()

    def _advance(self, tc):
        far = self.next_t is None or tc - self.next_t > self.period
        self.next_t = tc + self.period if far else self.next_t + self.period

    def _flush_pending(self):
        """At each due time take the first colour frame whose depth frame (same instant) is here.

        A colour frame whose depth was lost is skipped for the next one; only if depth stays missing for
        a whole period is a colour frame kept alone (empty depth, marked in frames.csv).
        """
        gap_max = self.a.max_depth_gap
        while True:
            with self.lock:
                if not self.colors:
                    return
                cmsg, wall, meta = self.colors[0]
                tc = _stamp(cmsg)
                if self.next_t is not None and tc < self.next_t - 1e-3:
                    self.colors.popleft()
                    continue
                best = min(self.depths, key=lambda d: abs(_stamp(d) - tc), default=None)
                if best is not None and abs(_stamp(best) - tc) <= gap_max:
                    dmsg = best
                else:
                    newest = _stamp(self.depths[-1]) if self.depths else -1e9
                    if newest <= tc + gap_max and time.time() - wall < 0.5:
                        return
                    if self.miss_since is None:
                        self.miss_since = tc
                    if tc - self.miss_since < self.period:
                        self.colors.popleft()
                        self.skipped += 1
                        continue
                    dmsg = None
                self.colors.popleft()
                self.miss_since = None
                self._advance(tc)
            self._queue(cmsg, dmsg, wall, meta)

    def _queue(self, cmsg, dmsg, wall, meta):
        try:
            self.q.put_nowait((self.idx, cmsg, dmsg, wall, meta))
            self.idx += 1
        except queue.Full:
            self.dropped += 1

    def _write_loop(self):
        while True:
            item = self.q.get()
            if item is None:
                return
            try:
                self._write(*item)
            except Exception as e:
                self.get_logger().error(f'frame {item[0]}: {e}')

    def _write(self, i, cmsg, dmsg, wall, meta):
        color = self.bridge.imgmsg_to_cv2(cmsg, 'bgr8')
        if self.a.color_frames:
            cv2.imwrite(os.path.join(self.out, 'color', f'{i:06d}.jpg'), color,
                        [cv2.IMWRITE_JPEG_QUALITY, self.a.jpg_quality])
        tc = _stamp(cmsg)
        td, gap_ms, valid = '', '', ''
        depth = None
        if dmsg is not None:
            depth = self.bridge.imgmsg_to_cv2(dmsg, 'passthrough')
            if depth.dtype != np.uint16:
                depth = (depth * 1000.0).astype(np.uint16) if depth.dtype == np.float32 else depth.astype(np.uint16)
            td = f'{_stamp(dmsg):.6f}'
            gap_ms = f'{(_stamp(dmsg) - tc) * 1000.0:.1f}'
            valid = f'{100.0 * np.count_nonzero(depth) / depth.size:.1f}'
        else:
            self.no_depth += 1
        self.csv.writerow([i, f'{tc:.6f}', td, gap_ms, f'{wall:.3f}', valid])
        self.meta_f.write(json.dumps({'idx': i, 'stamp': tc,
                                      **{k: json.loads(v) for k, v in meta.items() if v}}) + '\n')
        self._video(color, depth)
        self.saved += 1
        self.first_t = tc if self.first_t is None else self.first_t
        self.last_t = tc
        if self.saved % 20 == 0:
            self.csv_f.flush()
            self.meta_f.flush()

    def _video(self, color, depth):
        """One video frame per saved frame in each file, so frame i is the same instant in all three."""
        h, w = color.shape[:2]
        if self.vid is None:
            self.vid = FFmpegWriter(os.path.join(self.out, 'color.mp4'), w, h, self.a.fps, 'bgr24', h264(self.a.crf))
            dh, dw = depth.shape[:2] if depth is not None else (h, w)
            self.dvid = FFmpegWriter(os.path.join(self.out, 'depth.mkv'), dw, dh, self.a.fps, 'gray16le', FFV1_16)
            self.prev = FFmpegWriter(os.path.join(self.out, 'depth_preview.mp4'), dw, dh, self.a.fps, 'bgr24',
                                     h264(self.a.crf)) if self.a.preview else None
        self.vid.write(color)
        dw, dh = self.dvid.w, self.dvid.h
        if depth is None:
            depth = np.zeros((dh, dw), np.uint16)
        elif depth.shape[:2] != (dh, dw):
            self.get_logger().error(f'depth size changed to {depth.shape[1]}x{depth.shape[0]}, '
                                    f'video is {dw}x{dh}: frame left empty', throttle_duration_sec=5.0)
            depth = np.zeros((dh, dw), np.uint16)
        self.dvid.write(depth)
        if self.prev is not None:
            lo, hi = self.a.vis_min * 1000.0, self.a.vis_max * 1000.0
            d8 = np.clip((depth.astype(np.float32) - lo) / (hi - lo) * 255.0, 0, 255).astype(np.uint8)
            vis = cv2.applyColorMap(255 - d8, cv2.COLORMAP_TURBO)
            vis[depth == 0] = 0
            self.prev.write(vis)

    def _dump_device(self):
        info = {}
        cli = self.dev_cli
        if cli is not None:
            if cli.wait_for_service(timeout_sec=5.0):
                fut = cli.call_async(DeviceInfo.Request())
                t0 = time.time()
                while not fut.done() and time.time() - t0 < 5.0:
                    time.sleep(0.05)
                if fut.done() and fut.result() is not None:
                    r = fut.result()
                    info = {k: getattr(r, k) for k in ('device_name', 'serial_number', 'firmware_version',
                                                       'usb_type_descriptor', 'firmware_update_id',
                                                       'sensors', 'physical_port') if hasattr(r, k)}
        with open(os.path.join(self.out, 'device.yaml'), 'w') as f:
            yaml.safe_dump(info or {'note': 'device_info service not answered'}, f, sort_keys=False)
        try:
            p = subprocess.run(['ros2', 'param', 'dump', CAM], capture_output=True, text=True, timeout=30)
            text = p.stdout if p.returncode == 0 and p.stdout.strip() else f'# ros2 param dump failed:\n# {p.stderr}'
        except (OSError, subprocess.TimeoutExpired) as e:
            text = f'# ros2 param dump failed: {e}\n'
        with open(os.path.join(self.out, 'camera_params.yaml'), 'w') as f:
            f.write(text)

    def _status(self):
        if self.a.duration > 0 and time.time() - self.t_start >= self.a.duration:
            raise SystemExit
        if self.saved == 0:
            if time.time() - self.t_start < 5.0:
                return
            self.get_logger().warn(f'no frames yet: is the camera up with depth on? ({self.a.color_topic}, '
                                   f'{self.a.depth_topic})', throttle_duration_sec=10.0)
            return
        span = (self.last_t - self.first_t) if self.saved > 1 else 0.0
        rate = (self.saved - 1) / span if span > 0 else 0.0
        if int(time.time() - self.t_start) % 5:
            return
        self.get_logger().info(f'{self.saved} frames, {rate:.1f} fps, without depth {self.no_depth}, '
                               f'dropped {self.dropped}')

    def close(self):
        self._flush_pending()
        self.q.put(None)
        self.writer.join(timeout=30.0)
        for v in (self.vid, self.dvid, self.prev):
            if v is not None:
                v.close()
        self.csv_f.close()
        self.meta_f.close()
        span = (self.last_t - self.first_t) if self.saved > 1 else 0.0
        summary = {'frames': self.saved, 'requested_fps': self.a.fps,
                   'achieved_fps': round((self.saved - 1) / span, 2) if span > 0 else 0.0,
                   'duration_s': round(span, 2), 'frames_without_depth': self.no_depth,
                   'dropped_disk_too_slow': self.dropped,
                   'colour_frames_skipped_depth_lost': self.skipped,
                   'color_topic': self.a.color_topic, 'depth_topic': self.a.depth_topic,
                   'depth_units': 'millimetres (uint16, 0 = no measurement)',
                   'depth_aligned_to_color': 'aligned_depth_to_color' in self.a.depth_topic,
                   'color_video': f'color.mp4 H.264 crf {self.a.crf}, full resolution',
                   'depth_video': 'depth.mkv FFV1 gray16le lossless, full resolution',
                   'files_mb': {os.path.basename(p): round(os.path.getsize(p) / 1e6, 1)
                                for p in sorted(glob(os.path.join(self.out, '*.m*')))},
                   'intrinsics_received': sorted(self.infos)}
        with open(os.path.join(self.out, 'summary.json'), 'w') as f:
            json.dump(summary, f, indent=2)
        print(f'[realsense_recorder] {summary["files_mb"]} MB, {self.saved} frames ({summary["achieved_fps"]} fps), '
              f'{self.no_depth} without depth, {self.dropped} dropped -> {self.out}', flush=True)


def extract(folder, first, last):
    """color.mp4 / depth.mkv frames first..last -> folder/frames/{color,depth}/NNNNNN.png."""
    out = os.path.join(folder, 'frames')
    for kind, src, fmt in (('color', 'color.mp4', 'rgb24'), ('depth', 'depth.mkv', 'gray16be')):
        path = os.path.join(folder, src)
        if not os.path.isfile(path):
            print(f'{path} missing, skipped')
            continue
        os.makedirs(os.path.join(out, kind), exist_ok=True)
        sel = f'between(n\\,{first}\\,{last})' if last >= 0 else f'gte(n\\,{first})'
        subprocess.run(['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', '-i', path,
                        '-vf', f'select={sel}', '-vsync', '0', '-pix_fmt', fmt,
                        '-start_number', str(first), os.path.join(out, kind, '%06d.png')], check=True)
        print(f'{kind}: {len(os.listdir(os.path.join(out, kind)))} frames -> {os.path.join(out, kind)}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--fps', type=float, default=10.0, help='frames per second to keep (1-30, default 10)')
    ap.add_argument('--out-dir', default='', help='folder to write (default logs/recordings/rs_<time>)')
    ap.add_argument('--duration', type=float, default=0.0, help='stop after this many seconds (0 = Ctrl+C)')
    ap.add_argument('--color-topic', default=f'{CAM}/color/image_raw')
    ap.add_argument('--depth-topic', default=f'{CAM}/aligned_depth_to_color/image_raw',
                    help='aligned depth (default) or the raw one, /camera/camera/depth/image_rect_raw')
    ap.add_argument('--crf', type=int, default=23,
                    help='H.264 quality of color.mp4: 18 near-lossless .. 28 small (default 23)')
    ap.add_argument('--color-frames', action='store_true', help='also keep every colour frame as a jpg')
    ap.add_argument('--jpg-quality', type=int, default=95)
    ap.add_argument('--max-depth-gap', type=float, default=0.03,
                    help='s: depth further from the colour stamp than this does not belong to the frame')
    ap.add_argument('--no-preview', dest='preview', action='store_false', help='no depth_preview.mp4')
    ap.add_argument('--vis-min', type=float, default=1.5, help='m: depth preview colour range (preview only)')
    ap.add_argument('--vis-max', type=float, default=3.6)
    ap.add_argument('--extract', default='', metavar='FOLDER',
                    help='no recording: write frames of a recording back out as PNGs (exact depth)')
    ap.add_argument('--first', type=int, default=0)
    ap.add_argument('--last', type=int, default=-1)
    a, ros_args = ap.parse_known_args()
    if a.extract:
        return extract(a.extract, a.first, a.last)
    if not 1.0 <= a.fps <= 30.0:
        ap.error('--fps must be between 1 and 30')
    if not a.out_dir:
        a.out_dir = os.path.join(_WS_SRC, 'logs', 'recordings',
                                 datetime.datetime.now().strftime('rs_%Y%m%d_%H%M%S'))
    rclpy.init(args=ros_args)
    node = Recorder(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, SystemExit):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
