#!/usr/bin/env python3
"""Measure RealSense depth accuracy against a known distance (flat target, camera facing it).

Run inside the container while depth_test.launch.py is running, with a flat wall/board filling the
centre of the image at a distance you measured:

    python3 depth_accuracy.py --truth 1.50 --label high_accuracy
    python3 depth_accuracy.py --summary                      # table of all saved measurements

Per measurement (default 100 frames, centre ROI of 100x100 px) it reports:
  fill rate        fraction of ROI pixels with a valid depth
  error (bias)     plane-fit distance minus ground truth      -> accuracy
  temporal noise   mean over pixels of std over time          -> repeatability
  spatial noise    RMS of 3D points around the fitted plane   -> Intel's "RMS error" (needs flat target)
  tilt             angle between plane normal and optical axis (large => align the target better)
Results are appended to depth_accuracy.csv next to this script.
"""
import argparse
import csv
import os
import time

import warnings

import numpy as np

warnings.filterwarnings("ignore", category=RuntimeWarning)

HERE = os.path.dirname(os.path.realpath(__file__))
CSV_PATH = os.path.join(HERE, 'depth_accuracy.csv')
FIELDS = ['time', 'label', 'truth_m', 'plane_dist_m', 'median_m', 'error_mm', 'error_pct', 'fill_pct',
          'temporal_noise_mm', 'spatial_rms_mm', 'tilt_deg', 'frames', 'roi_px']


def fit_plane(pts):
    """Least-squares plane through Nx3 points -> (unit normal pointing toward camera, d, rms residual)."""
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts - c, full_matrices=False)
    n = vt[2]
    if n[2] > 0:
        n = -n
    d = -float(n @ c)
    res = (pts - c) @ n
    return n, d, float(np.sqrt(np.mean(res ** 2)))


def analyse(stack, scale):
    """stack: frames x H x W raw depth. Returns dict of metrics."""
    z = stack.astype(np.float64) * scale
    valid = (stack > 0)
    fill = float(valid.mean())
    ok = valid.mean(axis=0) >= 0.8
    if ok.sum() < 50:
        raise RuntimeError('Too few valid depth pixels in the ROI (target too close/far, or no texture/IR?)')
    zm = np.where(valid, z, np.nan)
    mean_img = np.nanmean(zm, axis=0)
    temporal = float(np.nanmean(np.nanstd(zm, axis=0)[ok]))
    return fill, mean_img, ok, temporal


def measure(args):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = Node('depth_accuracy')
    bridge = CvBridge()
    state = {'frames': [], 'K': None, 'scale': None, 'shape': None}
    base = args.topic.rsplit('/', 1)[0]
    info_topic = args.info or base + '/camera_info'

    def on_info(m):
        state['K'] = np.array(m.k, dtype=np.float64).reshape(3, 3)

    def on_img(m):
        if len(state['frames']) >= args.frames:
            return
        img = bridge.imgmsg_to_cv2(m, desired_encoding='passthrough')
        if state['scale'] is None:
            state['scale'] = 1.0 if img.dtype == np.float32 else args.scale
            state['shape'] = img.shape
        img = np.nan_to_num(img.astype(np.float64 if img.dtype == np.float32 else np.uint16))
        state['frames'].append(img)

    node.create_subscription(CameraInfo, info_topic, on_info, 1)
    node.create_subscription(Image, args.topic, on_img, qos_profile_sensor_data)

    t0 = time.time()
    while rclpy.ok() and (len(state['frames']) < args.frames or state['K'] is None):
        rclpy.spin_once(node, timeout_sec=0.1)
        if time.time() - t0 > 30:
            raise SystemExit(f'Timeout: got {len(state["frames"])} frames on {args.topic}, camera_info={state["K"] is not None}. '
                             'Is depth_test.launch.py running?')
    node.destroy_node()
    rclpy.shutdown()

    H, W = state['shape']
    cx, cy = W // 2, H // 2
    x0, x1 = cx - args.roi_w // 2, cx + args.roi_w // 2
    y0, y1 = cy - args.roi_h // 2, cy + args.roi_h // 2
    stack = np.stack(state['frames'])[:, y0:y1, x0:x1]
    K, scale = state['K'], state['scale']

    fill, mean_img, ok, temporal = analyse(stack, scale)
    v, u = np.nonzero(ok)
    zz = mean_img[v, u]
    X = (u + x0 - K[0, 2]) * zz / K[0, 0]
    Y = (v + y0 - K[1, 2]) * zz / K[1, 1]
    pts = np.column_stack([X, Y, zz])
    n, d, rms = fit_plane(pts)
    plane_z = -d / n[2]
    tilt = float(np.degrees(np.arccos(min(1.0, abs(n[2])))))
    median = float(np.median(zz))
    err = (plane_z - args.truth) * 1000.0

    row = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'), label=args.label, truth_m=args.truth,
               plane_dist_m=round(plane_z, 4), median_m=round(median, 4), error_mm=round(err, 1),
               error_pct=round(100.0 * (plane_z - args.truth) / args.truth, 2), fill_pct=round(100 * fill, 1),
               temporal_noise_mm=round(temporal * 1000, 2), spatial_rms_mm=round(rms * 1000, 2),
               tilt_deg=round(tilt, 1), frames=len(stack), roi_px=f'{args.roi_w}x{args.roi_h}')
    new = not os.path.exists(CSV_PATH)
    with open(CSV_PATH, 'a', newline='') as f:
        w = csv.DictWriter(f, FIELDS)
        if new:
            w.writeheader()
        w.writerow(row)

    print(f"\n  truth {args.truth:.3f} m   measured {plane_z:.3f} m   error {err:+.1f} mm ({row['error_pct']:+.2f} %)")
    print(f"  fill rate {row['fill_pct']} %   temporal noise {row['temporal_noise_mm']} mm   "
          f"spatial RMS {row['spatial_rms_mm']} mm   tilt {row['tilt_deg']} deg")
    if tilt > 3:
        print('  WARNING: target is tilted >3 deg to the camera axis; realign for a cleaner accuracy number.')
    if fill < 0.9:
        print('  WARNING: fill rate < 90 %: target may be too glossy/dark/untextured, or out of range.')
    print(f'  saved to {CSV_PATH}')


def summary():
    if not os.path.exists(CSV_PATH):
        raise SystemExit('No measurements yet.')
    rows = list(csv.DictReader(open(CSV_PATH)))
    print(f"{'label':<18}{'truth m':>8}{'meas m':>9}{'err mm':>9}{'err %':>7}{'fill %':>7}{'t.noise':>8}{'s.RMS':>7}{'tilt':>6}")
    for r in sorted(rows, key=lambda r: (r['label'], float(r['truth_m']))):
        print(f"{r['label']:<18}{float(r['truth_m']):>8.2f}{float(r['plane_dist_m']):>9.3f}{float(r['error_mm']):>9.1f}"
              f"{float(r['error_pct']):>7.2f}{float(r['fill_pct']):>7.1f}{float(r['temporal_noise_mm']):>8.2f}"
              f"{float(r['spatial_rms_mm']):>7.2f}{float(r['tilt_deg']):>6.1f}")


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--truth', type=float, help='true camera-to-target distance in metres')
    p.add_argument('--label', default='default', help='name of the configuration being tested (preset, filters...)')
    p.add_argument('--frames', type=int, default=100)
    p.add_argument('--roi-w', type=int, default=100)
    p.add_argument('--roi-h', type=int, default=100)
    p.add_argument('--topic', default='/camera/camera/depth/image_rect_raw')
    p.add_argument('--info', default=None, help='camera_info topic (default: next to the image topic)')
    p.add_argument('--scale', type=float, default=0.001, help='metres per unit for 16UC1 depth (default 0.001)')
    p.add_argument('--summary', action='store_true', help='print the saved measurements and exit')
    a = p.parse_args()
    if a.summary:
        summary()
    elif a.truth is None:
        p.error('--truth is required (or use --summary)')
    else:
        measure(a)
