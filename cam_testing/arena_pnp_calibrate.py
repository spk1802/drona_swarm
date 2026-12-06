#!/usr/bin/env python3
"""PnP arena calibration: camera pose from 5 floor markers.

The pose comes from the 5 marker CENTRES (marker size and rotation do not matter) -> arena_pnp.yaml, which the
drona_controller hw launches read. (line_formation's corner method 2 was dropped here: 2.9 px against 0.3 px for
the centres on 2026-12-03.)

Two marker types (--method, or method:= in arena_pnp_calibrate.launch.py):
  whycode (default): 4 WhyCode corners (5-bit ids) + 1 plain WhyCon centre, read from /whycode_node/markers.
                     Also measures WhyCon's range error (range_scale).
  aruco            : 5 ArUco markers detected in the colour image itself (no WhyCode needed). Marker centres
                     = intersection of each square's diagonals (the exact projected centre, any rotation).
                     range_scale cannot be measured this way: 1.0, or --range-scale.

Why: WhyCon's own 4-corner calibration (arena_calibrate.sh, coords_method 2) and a floor homography both
go wrong once the drone is above the floor. This script instead solves the camera's full 3D pose
(rotation + position) relative to the arena with cv2.solvePnP. arena_pnp_localizer.py then places each
marker along its pixel ray, which keeps x/y right at any height.

Run inside the container, with ONLY the 5 floor markers in view and WhyCode in camera-centric mode
(no calib:=), at the SAME colour profile you will fly with:

  T1: ros2 launch magis_ros_controller hw_whycode.launch.py num_markers:=5
  T2: ros2 run cam_testing arena_pnp_calibrate.py            [--config X.yaml] [--seconds 5] [--out Y.yaml]

  ArUco: ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco   (camera + this script)

Marker positions come from arena_pnp_markers.yaml (corners/centre for whycode, aruco: for aruco).
Output: arena_pnp.yaml (next to this script), the same file for both methods.
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)


def whycode_to_cv(p):
    """WhyCode coords_method 0 (x = depth, y = image-left, z = image-up) -> OpenCV camera frame
    (x = image-right, y = image-down, z = depth)."""
    return np.array([-p.y, -p.z, p.x])


def cluster(dets, radius_px):
    """dets: list of (id, u, v, range). Group detections of the same still marker by pixel position."""
    cl = []
    for i, u, v, r in dets:
        for c in cl:
            if (c['u'] - u) ** 2 + (c['v'] - v) ** 2 <= radius_px ** 2:
                break
        else:
            c = {'u': u, 'v': v, 'rows': []}
            cl.append(c)
        c['rows'].append((i, u, v, r))
        c['u'] = float(np.mean([row[1] for row in c['rows']]))
        c['v'] = float(np.mean([row[2] for row in c['rows']]))
    out = []
    for c in cl:
        ids = [row[0] for row in c['rows']]
        out.append({'u': c['u'], 'v': c['v'], 'n': len(ids),
                    'id': max(set(ids), key=ids.count),
                    'range': float(np.median([row[3] for row in c['rows']]))})
    return out


def solve(cv2, K, D, img_pts, wld_pts, guess=None):
    ip = np.array(img_pts, float).reshape(-1, 1, 2)
    wp = np.array(wld_pts, float).reshape(-1, 1, 3)
    if guess is None:
        ok, rv, tv = cv2.solvePnP(wp, ip, K, D, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            print('  IPPE failed (3 of the points are collinear?); retrying with SQPnP')
            ok, rv, tv = cv2.solvePnP(wp, ip, K, D, flags=cv2.SOLVEPNP_SQPNP)
    else:
        ok, rv, tv = cv2.solvePnP(wp, ip, K, D, guess[0].copy(), guess[1].copy(),
                                  useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise SystemExit('solvePnP failed.')
    return rv, tv


def diagonal_centre(c):
    """Exact projected centre of a square marker: intersection of its two diagonals (4x2 corners)."""
    p1, p2, p3, p4 = c
    d1, d2 = p3 - p1, p4 - p2
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-9:
        return c.mean(axis=0)
    t = ((p2[0] - p1[0]) * d2[1] - (p2[1] - p1[1]) * d2[0]) / den
    return p1 + t * d1


def collect_aruco(a, cfg):
    """Detect the configured ArUco markers for a.seconds; return img, wld, names, K, D, CameraInfo."""
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image

    ac = cfg.get('aruco')
    if not ac:
        raise SystemExit(f'No aruco: section in {a.config}.')
    markers = {int(k): np.array(v, float) for k, v in ac['markers'].items()}
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ac['dictionary'])),
                                  cv2.aruco.DetectorParameters())
    bridge = CvBridge()

    class N(Node):
        def __init__(self):
            super().__init__('arena_pnp_calibrate')
            self.frames, self.info, self.seen = 0, None, {}
            self.create_subscription(Image, a.image_topic, self.cb, 2)
            self.create_subscription(CameraInfo, a.info_topic, self.info_cb, 10)

        def cb(self, m):
            gray = bridge.imgmsg_to_cv2(m, 'mono8')
            corners, ids, _ = det.detectMarkers(gray)
            self.frames += 1
            if ids is None:
                return
            for c, i in zip(corners, ids.flatten()):
                if int(i) in markers:
                    self.seen.setdefault(int(i), []).append(diagonal_centre(c.reshape(4, 2).astype(float)))

        def info_cb(self, m):
            self.info = m

    rclpy.init()
    n = N()
    print(f'Collecting {a.seconds:.0f} s of ArUco detections (keep the markers still)...')
    t_end = time.time() + a.seconds
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    t_end = time.time() + 3.0
    while rclpy.ok() and n.info is None and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    n.destroy_node()
    rclpy.shutdown()

    if n.frames == 0:
        raise SystemExit(f'No images on {a.image_topic}. Is the camera running?')
    if n.info is None:
        raise SystemExit(f'No camera_info on {a.info_topic}.')
    print(f'{n.frames} frames: ' + ', '.join(
        f'id {i} seen {len(v)}x @ ({np.median(v, axis=0)[0]:.0f},{np.median(v, axis=0)[1]:.0f})'
        for i, v in sorted(n.seen.items())))
    img, wld, names = [], [], []
    for mid, w in sorted(markers.items()):
        pts = n.seen.get(mid, [])
        if len(pts) < 0.5 * n.frames:
            print(f'  aruco id {mid} not found (or seen in < 50 % of frames)')
            continue
        img.append(tuple(np.median(pts, axis=0)))
        wld.append((w[0], w[1], 0.0))
        names.append(f'aruco {mid}')
    if len(img) < 4:
        raise SystemExit(f'Need at least 4 of the ArUco ids in {a.config}; check the dictionary, ids and view.')
    K = np.array(n.info.k, float).reshape(3, 3)
    D = np.array(n.info.d, float) if len(n.info.d) else np.zeros(5)
    return img, wld, names, K, D, n.info


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--method', choices=('whycode', 'aruco'), default='whycode')
    p.add_argument('--config', default=os.path.join(HERE, 'arena_pnp_markers.yaml'))
    p.add_argument('--out', default=os.path.join(HERE, 'arena_pnp.yaml'))
    p.add_argument('--seconds', type=float, default=5.0)
    p.add_argument('--topic', default='/whycode_node/markers')
    p.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    p.add_argument('--image-topic', default='/camera/camera/color/image_raw', help='aruco only')
    p.add_argument('--range-scale', type=float, default=None,
                   help='aruco only: WhyCon range scale to store (default 1.0; whycode measures it)')
    p.add_argument('--radius-px', type=float, default=8.0, help='detections closer than this = one marker')
    p.add_argument('--centre-px', type=float, default=60.0,
                   help='max distance between the predicted and detected centre marker, pixels')
    a = p.parse_args()

    import cv2
    import rclpy
    cfg = yaml.safe_load(open(a.config))
    if a.method == 'aruco':
        img, wld, names, K, D, info = collect_aruco(a, cfg)
        rv, tv = solve(cv2, K, D, img, wld)
        rv, tv = solve(cv2, K, D, img, wld, (rv, tv))
        cl = None
        markers = {int(k): v for k, v in cfg['aruco']['markers'].items()}
        for mid, w in sorted(markers.items()):
            if f'aruco {mid}' not in names:
                pp, _ = cv2.projectPoints(np.array([[w[0], w[1], 0.0]]), rv, tv, K, D)
                u, v = pp.reshape(2)
                inside = 0 <= u < info.width and 0 <= v < info.height
                print(f'  missing aruco {mid} should be at pixel ({u:.0f},{v:.0f})'
                      + ('' if inside else ' - OUTSIDE the image: move it or the camera')
                      + '. Calibration uses the others only; less accurate, so fix it and rerun if you can.')
    else:
        from rclpy.node import Node
        from sensor_msgs.msg import CameraInfo
        from whycode_interfaces.msg import MarkerArray

        corners = {int(k): np.array(v, float) for k, v in cfg['corners'].items()}
        centre_w = np.array(cfg['centre'], float)

        class N(Node):
            def __init__(self):
                super().__init__('arena_pnp_calibrate')
                self.dets, self.frames, self.info = [], 0, None
                self.create_subscription(MarkerArray, a.topic, self.cb, 10)
                self.create_subscription(CameraInfo, a.info_topic, self.info_cb, 10)

            def cb(self, m):
                self.frames += 1
                for k in m.markers:
                    self.dets.append((k.id, k.u, k.v, float(np.linalg.norm(whycode_to_cv(k.position.position)))))

            def info_cb(self, m):
                self.info = m

        rclpy.init()
        n = N()
        print(f'Collecting {a.seconds:.0f} s of detections (keep the markers still)...')
        t_end = time.time() + a.seconds
        while rclpy.ok() and time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.05)
        t_end = time.time() + 3.0
        while rclpy.ok() and n.info is None and time.time() < t_end:
            rclpy.spin_once(n, timeout_sec=0.05)
        n.destroy_node()
        rclpy.shutdown()

        if n.frames == 0:
            raise SystemExit(f'No messages on {a.topic}. Is hw_whycode.launch.py (num_markers:=5) running?')
        if n.info is None:
            raise SystemExit(f'No camera_info on {a.info_topic}.')
        K = np.array(n.info.k, float).reshape(3, 3)
        D = np.array(n.info.d, float) if len(n.info.d) else np.zeros(5)
        info = n.info

        cl = [c for c in cluster(n.dets, a.radius_px) if c['n'] >= 0.5 * n.frames]
        print(f'{n.frames} frames, {len(cl)} steady markers: '
              + ', '.join(f"id {c['id']} @ ({c['u']:.0f},{c['v']:.0f})" for c in cl))

        used, img, wld, names = set(), [], [], []
        for cid, w in sorted(corners.items()):
            cand = [i for i, c in enumerate(cl) if c['id'] == cid and i not in used]
            if not cand:
                print(f'  corner id {cid} not found')
                continue
            i = max(cand, key=lambda j: cl[j]['n'])
            used.add(i)
            img.append((cl[i]['u'], cl[i]['v']))
            wld.append((w[0], w[1], 0.0))
            names.append(f'corner {cid}')
        rest = [i for i in range(len(cl)) if i not in used]

        if len(img) == 4:
            rv, tv = solve(cv2, K, D, img, wld)
            pred, _ = cv2.projectPoints(np.array([[*centre_w, 0.0]]), rv, tv, K, D)
            pred = pred.reshape(2)
            if rest:
                i = min(rest, key=lambda j: math.hypot(cl[j]['u'] - pred[0], cl[j]['v'] - pred[1]))
                dist = math.hypot(cl[i]['u'] - pred[0], cl[i]['v'] - pred[1])
                if dist <= a.centre_px:
                    img.append((cl[i]['u'], cl[i]['v']))
                    wld.append((centre_w[0], centre_w[1], 0.0))
                    names.append('centre')
                    rv, tv = solve(cv2, K, D, img, wld, (rv, tv))
                else:
                    print(f'  centre marker: nearest detection is {dist:.0f} px from where the corners put it; '
                          'not used (check its tape position)')
            else:
                print('  centre marker not detected; calibrating from the 4 corners only')
        elif len(img) == 3 and len(rest) == 1:
            i = rest[0]
            img.append((cl[i]['u'], cl[i]['v']))
            wld.append((centre_w[0], centre_w[1], 0.0))
            names.append('centre')
            rv, tv = solve(cv2, K, D, img, wld)
        else:
            raise SystemExit('Need the 4 corner ids, or 3 corners + the centre marker. Check ids in '
                             f'{a.config} against the list above, num_markers, and that nothing else is in view.')

    R, _ = cv2.Rodrigues(rv)
    C = (-R.T @ tv).reshape(3)
    if C[2] <= 0:
        lines = '\n'.join(f'    {nm:<10} world ({w[0]:.2f}, {w[1]:.2f})  seen at pixel ({u:.0f}, {v:.0f})'
                          for nm, (u, v), w in zip(names, img, wld))
        raise SystemExit(
            'Calibration rejected: the marker layout in the config is mirrored relative to the camera image\n'
            f'(solution puts the camera {abs(C[2]):.2f} m BELOW the floor).\n{lines}\n'
            'Origin (0,0) must be the marker at the image bottom-left, x toward the image right, y toward the\n'
            'image top (pixel v grows downward). Fix the ids/positions in ' + a.config + ' and rerun.')
    proj, _ = cv2.projectPoints(np.array(wld, float), rv, tv, K, D)
    err = np.linalg.norm(proj.reshape(-1, 2) - np.array(img), axis=1)
    tilt = math.degrees(math.acos(min(1.0, abs(R.T[:, 2] @ np.array([0, 0, -1.0])))))

    ratios = []
    for (u, v), w in zip(img, wld):
        if cl is None:
            break
        c = min(cl, key=lambda q: math.hypot(q['u'] - u, q['v'] - v))
        pred_range = float(np.linalg.norm(R @ np.array(w) + tv.reshape(3)))
        if c['range'] > 0:
            ratios.append(pred_range / c['range'])
    if cl is None:
        range_scale = a.range_scale if a.range_scale is not None else 1.0
    else:
        range_scale = float(np.median(ratios)) if ratios else 1.0

    print('\nPoint          reprojection error (px)')
    for nm, e in zip(names, err):
        print(f'  {nm:<12} {e:6.2f}')
    print(f'RMS {math.sqrt(float(np.mean(err ** 2))):.2f} px (good: < 2 px; large on one point = its tape position '
          'or id is wrong)')
    print(f'Camera position in the arena: x {C[0]:.3f}  y {C[1]:.3f}  height {C[2]:.3f} m, tilt {tilt:.1f} deg')
    if a.method == 'aruco':
        from arena_methods import layout as arena_layout
        for bad, text in arena_layout.arena_report(arena_layout.load_aruco(cfg, a.config)):
            print(('WARNING: ' if bad else 'Arena: ') + text)
    if cl is None:
        print(f'WhyCon range scale: {range_scale:.3f} (not measurable with ArUco; set circle_diameter to the '
              "drone marker's real size, or pass --range-scale)")
    else:
        print(f'WhyCon range scale: {range_scale:.3f} (1.00 = circle_diameter right; otherwise multiply '
              'circle_diameter by this, or leave it: the localizer applies it)')

    out = {
        'method': f'solvePnP on {a.method} floor markers (arena_pnp_calibrate.py)',
        'calibration_method': 1,
        'created': time.strftime('%Y-%m-%d %H:%M:%S'),
        'image_width': int(info.width), 'image_height': int(info.height),
        'K': K.tolist(), 'D': D.tolist(),
        'rvec': rv.reshape(3).tolist(), 'tvec': tv.reshape(3).tolist(),
        'camera_position': C.tolist(), 'tilt_deg': tilt,
        'reprojection_rms_px': math.sqrt(float(np.mean(err ** 2))),
        'range_scale': range_scale,
        'points': [{'name': nm, 'pixel': list(map(float, ip)), 'world': list(map(float, wp)),
                    'error_px': float(e)} for nm, ip, wp, e in zip(names, img, wld, err)],
    }
    with open(a.out, 'w') as fh:
        yaml.safe_dump(out, fh, sort_keys=False)
    print(f'Saved {a.out}')


if __name__ == '__main__':
    main()
