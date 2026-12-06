#!/usr/bin/env python3
"""CHECKERBOARD CALIBRATION of the USB webcam (focal length, centre, lens distortion).  Full steps: WEBCAM.md.

The RealSense ships factory values; a webcam does not, and WhyCode and the arena calibration need them. Do this once
per camera, resolution and focus setting. Opens the webcam itself with webcam_params.yaml (stop any camera launch
first: only one program can use the camera).

  ros2 run cam_testing webcam_checkerboard_calibrate.py --square-mm 40                 # 9x6 inner corners
  ros2 run cam_testing webcam_checkerboard_calibrate.py --board 7x5 --square-mm 100

--board      number of INNER corners, columns x rows (a board of 10 x 7 squares is 9x6)
--square-mm  side of one square in mm, measured on the print

While it runs (window; once on the host: xhost +local:)
  move the board over the WHOLE image, especially the four corners and edges; near and far; tilted up to ~40 deg.
  A view is saved automatically when the board is held still in a new pose.
  SPACE save this view now     u undo the last view     q finish and calibrate     ESC quit without saving
Without a display it only auto-captures and prints progress (Ctrl+C = finish).

Result: webcam_intrinsics.yaml next to this script (ROS camera_info format), used automatically by the camera node.
It is NOT written if the RMS reprojection error is above 1.0 px (--force overrides). The saved views go to
<repo>/logs/webcam_calibration/<time>/ ; re-solve them with  --images <that folder>.
After a new checkerboard calibration, REDO the arena calibration.

Other options: --frames 35, --device, --color-profile W,H,fps, --params, --out, --no-window, --images DIR, --force
"""
import argparse
import glob
import os
import shutil
import sys
import threading
import time

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import webcam_common as wc  # noqa: E402

MIN_VIEWS = 12
MAX_RMS = 1.0


def find_corners(gray, board):
    """Sub-pixel inner corners (N,1,2) or None."""
    ok, corners = cv2.findChessboardCornersSB(gray, board, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_ACCURACY)
    if ok:
        return corners.astype(np.float32)
    ok, corners = cv2.findChessboardCorners(gray, board, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_FAST_CHECK)
    if not ok:
        return None
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.001)
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), crit)


def pose_signature(corners, board):
    """(cx, cy, size, tilt_x, tilt_y) of a board view: used to keep only views that differ."""
    c = corners.reshape(board[1], board[0], 2)
    top, bottom = np.linalg.norm(c[0, -1] - c[0, 0]), np.linalg.norm(c[-1, -1] - c[-1, 0])
    left, right = np.linalg.norm(c[-1, 0] - c[0, 0]), np.linalg.norm(c[-1, -1] - c[0, -1])
    mid = corners.reshape(-1, 2).mean(0)
    return (float(mid[0]), float(mid[1]), float(top + bottom + left + right) / 4,
            float(top / max(bottom, 1e-6)), float(left / max(right, 1e-6)))


def is_new_pose(sig, saved, diag):
    for s in saved:
        d = np.sqrt(((sig[0] - s[0]) / (0.08 * diag)) ** 2 + ((sig[1] - s[1]) / (0.08 * diag)) ** 2
                    + (np.log(sig[2] / s[2]) / 0.15) ** 2 + ((sig[3] - s[3]) / 0.08) ** 2
                    + ((sig[4] - s[4]) / 0.08) ** 2)
        if d < 1.0:
            return False
    return True


def solve(board, square_m, points, size):
    """Calibrate; drop views far worse than the median and solve again."""
    obj = np.zeros((board[0] * board[1], 3), np.float32)
    obj[:, :2] = np.mgrid[0:board[0], 0:board[1]].T.reshape(-1, 2) * square_m
    pts = list(points)
    flags = cv2.CALIB_FIX_K3 if len(pts) < 20 else 0
    for attempt in range(2):
        rms, K, D, rv, tv = cv2.calibrateCamera([obj] * len(pts), pts, size, None, None, flags=flags)
        errs = []
        for p, r, t in zip(pts, rv, tv):
            q, _ = cv2.projectPoints(obj, r, t, K, D)
            errs.append(float(np.sqrt(np.mean(np.sum((q.reshape(-1, 2) - p.reshape(-1, 2)) ** 2, axis=1)))))
        limit = max(1.0, 2.0 * float(np.median(errs)))
        keep = [p for p, e in zip(pts, errs) if e <= limit]
        if attempt == 0 and MIN_VIEWS <= len(keep) < len(pts):
            print(f'dropping {len(pts) - len(keep)} view(s) with an error above {limit:.2f} px')
            pts = keep
            continue
        return float(rms), K, D.reshape(-1), pts


def uncovered(points, size, grid=(4, 3)):
    """Image cells (column, row) with hardly any board corner in them."""
    hit = np.zeros((grid[1], grid[0]), int)
    for p in points:
        for x, y in p.reshape(-1, 2):
            hit[min(grid[1] - 1, max(0, int(y / size[1] * grid[1]))),
                min(grid[0] - 1, max(0, int(x / size[0] * grid[0])))] += 1
    return [(c, r) for r in range(grid[1]) for c in range(grid[0]) if hit[r, c] < 10]


def write_intrinsics(path, K, D, size, rms, views, board, square_m, note):
    w, h = size
    data = {
        'image_width': int(w), 'image_height': int(h), 'camera_name': 'webcam',
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': [float(v) for v in K.reshape(-1)]},
        'distortion_model': 'plumb_bob',
        'distortion_coefficients': {'rows': 1, 'cols': 5, 'data': [float(v) for v in D[:5]]},
        'rectification_matrix': {'rows': 3, 'cols': 3, 'data': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]},
        'projection_matrix': {'rows': 3, 'cols': 4, 'data': [
            float(K[0, 0]), 0.0, float(K[0, 2]), 0.0, 0.0, float(K[1, 1]), float(K[1, 2]), 0.0, 0.0, 0.0, 1.0, 0.0]},
        'calibration': {'rms_px': round(rms, 4), 'views': int(views), 'board_inner_corners': list(board),
                        'square_mm': round(square_m * 1000, 3), 'date': time.strftime('%Y-%m-%d %H:%M'),
                        'camera': note},
    }
    with open(path, 'w') as fh:
        yaml.safe_dump(data, fh, sort_keys=False)


class Latest:
    """Reads the camera in a thread so the (slow) board search always gets the newest frame."""

    def __init__(self, cap):
        self.cap, self.frame, self.seq, self.run = cap, None, 0, True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def loop(self):
        while self.run:
            ok, frame, _ = self.cap.read()
            if ok:
                self.frame, self.seq = frame, self.seq + 1
            else:
                time.sleep(0.02)

    def close(self):
        self.run = False
        self.thread.join(timeout=2)
        self.cap.release()


def capture(a, board, save_dir):
    """(points, size, camera description) from the live camera; None if aborted with ESC."""
    cfg = wc.load_params(a.params)
    profile = wc.parse_profile(a.color_profile)
    if profile:
        cfg['width'], cfg['height'], cfg['fps'] = profile
    selector = a.device or cfg['device']
    if str(selector).startswith('/') and not str(selector).startswith('/dev/'):
        node, note = str(selector), 'video file'
    else:
        cam = wc.find_webcam(selector)
        node = cam['node']
        note = f"{cam['name']} (USB {cam['vid']}:{cam['pid']})"
    cap = wc.Capture(node, int(cfg['width']), int(cfg['height']), float(cfg['fps']), str(cfg['fourcc']))
    if cap.is_device:
        bad = wc.apply_controls(node, cfg)
        if bad:
            print('settings not applied: ' + ', '.join(bad))
    size = (int(cfg['width']), int(cfg['height']))
    now = {k: wc.read_control(node, k) if cap.is_device else None for k in ('autofocus', 'focus', 'zoom')}
    af = bool(now['autofocus']) if now['autofocus'] is not None else cfg['autofocus']
    focus = now['focus'] if now['focus'] is not None else cfg['focus']
    zoom = now['zoom'] if now['zoom'] is not None else cfg['zoom']
    note += f', {size[0]}x{size[1]}, autofocus {af}, focus {focus}, zoom {zoom}'
    if now['zoom'] not in (None, 0):
        print(f'WARNING: the camera is at zoom {zoom}, flights run at zoom 0 (webcam_params.yaml zoom: 0): '
              'this calibration would not fit them')
    if af:
        print('WARNING: autofocus is on: lock focus (webcam_params.yaml autofocus: false) or the lens model drifts')
    print(f'camera: {node}: {note}')
    window = None
    if not a.no_window and os.environ.get('DISPLAY'):
        try:
            cv2.namedWindow('checkerboard calibration', cv2.WINDOW_NORMAL)
            cv2.resizeWindow('checkerboard calibration', 1100, int(1100 * size[1] / size[0]))
            window = 'checkerboard calibration'
        except cv2.error:
            print('cannot open a window (run `xhost +local:` on the host): continuing without one')
    print(f'collecting {a.frames} views of a {board[0]}x{board[1]} board: move it around the whole image, hold it '
          'still briefly in each pose' + ('' if window else ' (no window: Ctrl+C to finish)'))

    cam_thread = Latest(cap)
    points, sigs, prev, last_saved, seq, aborted = [], [], None, 0.0, 0, False
    diag = float(np.hypot(*size))

    def save(corners, frame, why):
        points.append(corners)
        sigs.append(pose_signature(corners, board))
        cv2.imwrite(os.path.join(save_dir, f'view_{len(points):03d}.png'), frame)
        left = uncovered(points, size)
        print(f'  view {len(points):2d}/{a.frames} saved ({why}); image cells still empty: {len(left)}/12', flush=True)

    try:
        while len(points) < a.frames:
            if cam_thread.seq == seq:
                time.sleep(0.01)
                if window and cv2.waitKey(1) & 0xFF in (27, ord('q')):
                    break
                continue
            seq, frame = cam_thread.seq, cam_thread.frame.copy()
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners = find_corners(gray, board)
            status = 'board not found'
            if corners is not None:
                now = time.time()
                steady = prev is not None and now - prev[1] < 1.5 and float(np.abs(corners - prev[0]).max()) < 3.0
                prev = (corners, now)
                if not steady:
                    status = 'found: hold still'
                elif now - last_saved < 1.0:
                    status = 'saved'
                elif is_new_pose(pose_signature(corners, board), sigs, diag):
                    save(corners, frame, 'auto')
                    last_saved, status = now, 'saved'
                else:
                    status = 'too similar to a saved view: move / tilt it'
            if window:
                view = frame.copy()
                for c, r in uncovered(points, size):
                    cv2.rectangle(view, (c * size[0] // 4 + 4, r * size[1] // 3 + 4),
                                  ((c + 1) * size[0] // 4 - 4, (r + 1) * size[1] // 3 - 4), (0, 0, 255), 1)
                if corners is not None:
                    cv2.drawChessboardCorners(view, board, corners, True)
                text = f'{len(points)}/{a.frames}  {status}   [space] save  [u] undo  [q] calibrate  [esc] abort'
                cv2.putText(view, text, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4)
                cv2.putText(view, text, (12, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.imshow(window, view)
                key = cv2.waitKey(1) & 0xFF
                if key == 27:
                    aborted = True
                    break
                if key == ord('q'):
                    break
                if key == ord(' ') and corners is not None:
                    save(corners, frame, 'space')
                    last_saved = time.time()
                if key == ord('u') and points:
                    points.pop()
                    sigs.pop()
                    os.remove(os.path.join(save_dir, f'view_{len(points) + 1:03d}.png'))
                    print(f'  removed the last view ({len(points)} left)')
    except KeyboardInterrupt:
        print()
    finally:
        cam_thread.close()
        if window:
            cv2.destroyAllWindows()
    return None if aborted else (points, size, note)


def from_images(folder, board):
    points, size = [], None
    files = sorted(glob.glob(os.path.join(folder, '*.png')) + glob.glob(os.path.join(folder, '*.jpg')))
    for f in files:
        gray = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            continue
        this = (gray.shape[1], gray.shape[0])
        if size and this != size:
            raise SystemExit(f'{f} is {this[0]}x{this[1]}, others are {size[0]}x{size[1]}: one resolution per run')
        size = this
        corners = find_corners(gray, board)
        print(f'{os.path.basename(f)}: {"found" if corners is not None else "no board"}')
        if corners is not None:
            points.append(corners)
    return points, size, f'images from {folder}'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--square-mm', type=float, required=True)
    p.add_argument('--board', default='9x6')
    p.add_argument('--frames', type=int, default=35)
    p.add_argument('--device', default='')
    p.add_argument('--color-profile', default='')
    p.add_argument('--params', default=wc.PARAMS_FILE)
    p.add_argument('--out', default='', help='default: webcam_intrinsics.yaml for 1280x720, '
                   'webcam_intrinsics_<W>x<H>.yaml for any other size (the 720p file is never overwritten)')
    p.add_argument('--save-dir', default='')
    p.add_argument('--images', default='')
    p.add_argument('--no-window', action='store_true')
    p.add_argument('--force', action='store_true')
    a = p.parse_args()
    board = tuple(int(v) for v in a.board.lower().split('x'))
    if len(board) != 2 or min(board) < 3:
        raise SystemExit('--board must be like 9x6 (inner corners)')

    save_dir = a.save_dir or os.path.join(os.path.dirname(HERE), 'logs', 'webcam_calibration',
                                          time.strftime('%Y%m%d-%H%M%S'))
    if a.images:
        result = from_images(a.images, board)
    else:
        os.makedirs(save_dir, exist_ok=True)
        try:
            result = capture(a, board, save_dir)
        except RuntimeError as e:
            raise SystemExit(str(e))
    if result is None:
        raise SystemExit('aborted: nothing saved')
    points, size, note = result
    if len(points) < MIN_VIEWS:
        raise SystemExit(f'only {len(points)} usable views: at least {MIN_VIEWS} are needed (25-40 is better).')

    rms, K, D, used = solve(board, a.square_mm / 1000.0, points, size)
    print(f'\nRMS reprojection error {rms:.3f} px over {len(used)} views: '
          + ('GOOD' if rms < 0.5 else 'acceptable' if rms <= MAX_RMS else 'POOR'))
    print(f'fx {K[0, 0]:.1f}  fy {K[1, 1]:.1f}  cx {K[0, 2]:.1f}  cy {K[1, 2]:.1f}   (image {size[0]}x{size[1]}, '
          f'horizontal field of view {2 * np.degrees(np.arctan(size[0] / 2 / K[0, 0])):.1f} deg)')
    print('distortion k1 k2 p1 p2 k3: ' + ' '.join(f'{v:.4f}' for v in D[:5]))
    problems = []
    if abs(K[0, 0] - K[1, 1]) > 0.02 * K[0, 0]:
        problems.append('fx and fy differ by more than 2 %: board not flat, or poses too similar')
    if abs(K[0, 2] - size[0] / 2) > 0.08 * size[0] or abs(K[1, 2] - size[1] / 2) > 0.08 * size[1]:
        problems.append('the optical centre is far from the image centre: add more varied poses')
    missing = uncovered(used, size)
    if missing:
        rows, cols = ('top', 'middle', 'bottom'), ('far left', 'left', 'right', 'far right')
        names = [f'{rows[r]} {cols[c]}' for c, r in missing]
        problems.append(f'no board in these parts of the image: {", ".join(names)} (distortion there is a guess)')
    for msg in problems:
        print('WARNING: ' + msg)
    if rms > MAX_RMS and not a.force:
        raise SystemExit(f'NOT saved: error above {MAX_RMS} px. Use a flat rigid board, good light, hold it still; '
                         'or --force to save anyway.')
    a.out = a.out or wc.intrinsics_file(*size)
    if os.path.isfile(a.out):
        os.makedirs(save_dir, exist_ok=True)
        shutil.copy(a.out, os.path.join(save_dir, 'previous_intrinsics.yaml'))
        print(f'previous calibration backed up to {save_dir}/previous_intrinsics.yaml')
    write_intrinsics(a.out, K, D, size, rms, len(used), board, a.square_mm / 1000.0, note)
    print(f'saved {a.out}')
    if not a.images:
        print(f'views kept in {save_dir}')
    print('Next: redo the ARENA calibration (ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco).')


if __name__ == '__main__':
    main()
