#!/usr/bin/env python3
"""Arena floor flatness: height map of the floor from the RealSense depth stream, as a heatmap.

Separate from the calibration (writes nothing that the flight stack reads).

    ros2 launch cam_testing arena_flatness.launch.py                 (camera + this script, 1280x720 @ 30)
    ros2 run cam_testing arena_flatness.py --seconds 10 --cell 0.03  (camera already running with aligned depth)

How it works
  1. Averages --seconds of depth aligned to the colour image (per pixel mean and std, zeros = no data).
     Single D435 depth pixels are noisy at 3 m (~1-2 % of range); averaging many frames brings the mean
     down to a few mm on a static floor.
  2. Finds the 5 ArUco floor markers (arena_pnp_markers.yaml, aruco: section) in the colour image and reads
     their 3D position from the averaged depth (median over a small window at each centre).
  3. Rigid fit (Kabsch) of those 5 camera-frame points to their tape-measured arena positions gives the
     arena frame: origin bottom-left marker, x image right, y image top, z up, with z = 0 through the markers.
  4. Back-projects every floor pixel into the arena frame and bins it on a --cell grid.
Outputs (logs/flatness/<YYYYmmdd-HHMMSS>/):
  height_vs_markers.png  z of the floor relative to the plane through the markers (what the drone sees as
                         z = 0 after the PnP calibration)
  bumps.png              z relative to the best-fit plane of the floor itself (tilt removed: bumps and dips)
  noise.png              per-cell depth noise (std over frames); cells with large noise are not trustworthy
  grid.csv, report.txt, flatness.npz
"""
import argparse
import os
import time

import numpy as np
import yaml

_WS_SRC = next((p for p in ('/ws/src/drona_swarm', '/ws/src')
                if os.path.isdir(os.path.join(p, 'cam_testing'))), '/ws/src')

HERE = os.path.dirname(os.path.realpath(__file__))


def diagonal_centre(c):
    """Intersection of the two diagonals of a 4-corner quad (exact centre under perspective)."""
    p1, p2, p3, p4 = c
    d1, d2 = p3 - p1, p4 - p2
    A = np.array([d1, -d2]).T
    try:
        s = np.linalg.solve(A, p2 - p1)[0]
        return p1 + s * d1
    except np.linalg.LinAlgError:
        return c.mean(axis=0)


def kabsch(Q, P):
    """R, t with P ~= R @ Q + t (least squares, no scale)."""
    qc, pc = Q.mean(0), P.mean(0)
    H = (Q - qc).T @ (P - pc)
    U, _, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1.0, 1.0, d]) @ U.T
    return R, pc - R @ qc


def robust_plane(x, y, z, iters=5, k=3.0):
    """z = a x + b y + c, refit after dropping points beyond k sigma. Returns (a, b, c), inlier mask."""
    m = np.isfinite(z)
    for _ in range(iters):
        A = np.c_[x[m], y[m], np.ones(m.sum())]
        coef, *_ = np.linalg.lstsq(A, z[m], rcond=None)
        r = z - (coef[0] * x + coef[1] * y + coef[2])
        s = np.std(r[m])
        new = np.isfinite(z) & (np.abs(r) < k * max(s, 1e-4))
        if new.sum() == m.sum():
            break
        m = new
    return coef, m


def collect(a, markers, det):
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image

    bridge = CvBridge()

    class N(Node):
        def __init__(self):
            super().__init__('arena_flatness')
            self.info, self.n_depth, self.n_col = None, 0, 0
            self.sum = self.sum2 = self.cnt = None
            self.seen = {}
            self.last_color = None
            self.create_subscription(Image, a.depth_topic, self.depth_cb, 5)
            self.create_subscription(Image, a.image_topic, self.color_cb, 2)
            self.create_subscription(CameraInfo, a.info_topic, lambda m: setattr(self, 'info', m), 10)

        def depth_cb(self, m):
            d = bridge.imgmsg_to_cv2(m, 'passthrough').astype(np.float64)
            if m.encoding == '16UC1':
                d *= 0.001
            v = d > 0
            if self.sum is None:
                self.sum, self.sum2, self.cnt = np.zeros_like(d), np.zeros_like(d), np.zeros(d.shape, np.int32)
            self.sum[v] += d[v]
            self.sum2[v] += d[v] ** 2
            self.cnt += v
            self.n_depth += 1

        def color_cb(self, m):
            import cv2
            self.last_color = bridge.imgmsg_to_cv2(m, 'bgr8')
            gray = cv2.cvtColor(self.last_color, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = det.detectMarkers(gray)
            self.n_col += 1
            if ids is None:
                return
            for c, i in zip(corners, ids.flatten()):
                if int(i) in markers:
                    self.seen.setdefault(int(i), []).append(diagonal_centre(c.reshape(4, 2).astype(float)))

    rclpy.init()
    n = N()
    print(f'Averaging {a.seconds:.0f} s of aligned depth (keep the arena empty and still)...', flush=True)
    t_end = time.time() + a.seconds
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_node()
    rclpy.shutdown()
    if n.sum is None or n.info is None:
        raise SystemExit(f'No depth on {a.depth_topic} or no camera_info on {a.info_topic}: is the camera running '
                         'with align_depth.enable:=true? (use arena_flatness.launch.py)')
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--seconds', type=float, default=10.0, help='averaging time, s')
    ap.add_argument('--cell', type=float, default=0.03, help='heatmap cell size, m')
    ap.add_argument('--margin', type=float, default=0.0,
                    help='m added around the marker rectangle (negative = shrink)')
    ap.add_argument('--min-frames', type=float, default=0.5,
                    help='pixel used only if it had depth in this fraction of frames')
    ap.add_argument('--clip', type=float, default=0.15,
                    help='|z| above this (m) is treated as an object on the floor, not floor')
    ap.add_argument('--config', default=os.path.join(HERE, 'arena_pnp_markers.yaml'))
    ap.add_argument('--out-dir', default=os.path.join(_WS_SRC, 'logs', 'flatness'))
    ap.add_argument('--depth-topic', default='/camera/camera/aligned_depth_to_color/image_raw')
    ap.add_argument('--image-topic', default='/camera/camera/color/image_raw')
    ap.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    a, _ = ap.parse_known_args()

    import cv2
    cfg = yaml.safe_load(open(a.config))['aruco']
    markers = {int(k): np.array(v, float) for k, v in cfg['markers'].items()}
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg['dictionary'])),
                                  cv2.aruco.DetectorParameters())
    n = collect(a, markers, det)

    K = np.array(n.info.k, float).reshape(3, 3)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    H, W = n.sum.shape
    if (W, H) != (n.info.width, n.info.height):
        raise SystemExit(f'depth is {W}x{H} but colour camera_info is {n.info.width}x{n.info.height}: '
                         'depth must be aligned to colour')
    good = n.cnt >= max(1, a.min_frames * n.n_depth)
    mean = np.where(good, n.sum / np.maximum(n.cnt, 1), np.nan)
    std = np.where(good, np.sqrt(np.maximum(n.sum2 / np.maximum(n.cnt, 1) - mean ** 2, 0)), np.nan)
    print(f'{n.n_depth} depth frames, {n.n_col} colour frames, {100 * good.mean():.0f} % pixels with depth')

    Q, P, used = [], [], []
    for i, wp in sorted(markers.items()):
        if len(n.seen.get(i, [])) < 3:
            print(f'  marker {i}: not detected')
            continue
        u, v = np.median(np.array(n.seen[i]), axis=0)
        r = 6
        win = mean[max(0, int(v) - r):int(v) + r + 1, max(0, int(u) - r):int(u) + r + 1]
        Z = np.nanmedian(win) if np.isfinite(win).any() else np.nan
        if not np.isfinite(Z):
            print(f'  marker {i}: no depth at pixel ({u:.0f}, {v:.0f})')
            continue
        Q.append([(u - cx) * Z / fx, (v - cy) * Z / fy, Z])
        P.append([wp[0], wp[1], 0.0])
        used.append(i)
        print(f'  marker {i}: pixel ({u:6.1f}, {v:6.1f})  depth {Z:.3f} m')
    if len(used) < 3:
        raise SystemExit('Need at least 3 ArUco markers with depth (corners + centre: arena_pnp_markers.yaml).')
    Q, P = np.array(Q), np.array(P)
    R, t = kabsch(Q, P)
    if np.linalg.det(R) < 0 or (R @ np.array([0, 0, 1.0]))[2] > 0:
        raise SystemExit('Marker layout looks mirrored (camera would be below the floor): check ids in '
                         'arena_pnp_markers.yaml.')
    fit_res = np.linalg.norm((Q @ R.T + t) - P, axis=1)
    cam_pos = t
    ratios = [np.linalg.norm(Q[i] - Q[j]) / np.linalg.norm(P[i] - P[j])
              for i in range(len(P)) for j in range(i + 1, len(P)) if np.linalg.norm(P[i] - P[j]) > 0.5]

    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    m = np.isfinite(mean)
    Zc = mean[m]
    pc = np.c_[(uu[m] - cx) * Zc / fx, (vv[m] - cy) * Zc / fy, Zc]
    pa = pc @ R.T + t
    sa = std[m]
    lo = P[:, :2].min(0) - a.margin
    hi = P[:, :2].max(0) + a.margin
    inside = (pa[:, 0] >= lo[0]) & (pa[:, 0] <= hi[0]) & (pa[:, 1] >= lo[1]) & (pa[:, 1] <= hi[1])
    floor = inside & (np.abs(pa[:, 2]) < a.clip)
    objects = inside & ~floor
    x, y, z, s = pa[floor, 0], pa[floor, 1], pa[floor, 2], sa[floor]

    coef, inl = robust_plane(x, y, z)
    resid = z - (coef[0] * x + coef[1] * y + coef[2])
    tilt_x = np.degrees(np.arctan(coef[0]))
    tilt_y = np.degrees(np.arctan(coef[1]))

    nx = int(np.ceil((hi[0] - lo[0]) / a.cell))
    ny = int(np.ceil((hi[1] - lo[1]) / a.cell))
    ix = np.clip(((x - lo[0]) / a.cell).astype(int), 0, nx - 1)
    iy = np.clip(((y - lo[1]) / a.cell).astype(int), 0, ny - 1)
    idx = iy * nx + ix

    def grid(vals):
        sm = np.bincount(idx, vals, nx * ny)
        ct = np.bincount(idx, None, nx * ny)
        g = np.full(nx * ny, np.nan)
        g[ct > 0] = sm[ct > 0] / ct[ct > 0]
        return g.reshape(ny, nx), ct.reshape(ny, nx)

    g_z, g_n = grid(z)
    g_r, _ = grid(resid)
    g_s, _ = grid(s)
    g_se = g_s / np.sqrt(np.maximum(g_n, 1) * max(n.n_depth, 1))

    out = os.path.join(a.out_dir, time.strftime('%Y%m%d-%H%M%S'))
    os.makedirs(out, exist_ok=True)

    def st(v):
        v = v[np.isfinite(v)] * 1000
        return (f'mean {v.mean():+6.1f}  rms {np.sqrt(np.mean(v ** 2)):5.1f}  p5 {np.percentile(v, 5):+6.1f}  '
                f'p95 {np.percentile(v, 95):+6.1f}  min {v.min():+6.1f}  max {v.max():+6.1f} mm')
    hi_c = np.unravel_index(np.nanargmax(g_r), g_r.shape)
    lo_c = np.unravel_index(np.nanargmin(g_r), g_r.shape)
    cc = lambda c: (lo[0] + (c[1] + 0.5) * a.cell, lo[1] + (c[0] + 0.5) * a.cell)  # noqa: E731
    lines = [
        f'Arena flatness: {out}',
        f'{n.n_depth} depth frames over {a.seconds:.0f} s, image {W}x{H}, cell {a.cell * 100:.0f} cm, '
        f'area x {lo[0]:.2f}..{hi[0]:.2f}  y {lo[1]:.2f}..{hi[1]:.2f} m',
        f'markers used {used}; fit residual per marker (mm): '
        + ', '.join(f'{i}:{r * 1000:.0f}' for i, r in zip(used, fit_res)),
        f'camera position from depth: ({cam_pos[0]:.3f}, {cam_pos[1]:.3f}, {cam_pos[2]:.3f}) m',
        f'depth scale check (measured / taped marker distances): mean {np.mean(ratios):.4f}  '
        f'(1.0 = depth agrees with the tape; 1.01 = depth 1 % long)',
        '',
        'Floor height relative to the plane through the markers (z = 0 for the drone):',
        '  per cell ' + st(g_z),
        f'Best-fit floor plane vs marker plane: tilt {tilt_x:+.2f} deg along x, {tilt_y:+.2f} deg along y, '
        f'offset {coef[2] * 1000:+.1f} mm at the origin',
        'Bumps and dips (relative to the best-fit floor plane, tilt removed):',
        '  per cell ' + st(g_r),
        f'  highest cell {np.nanmax(g_r) * 1000:+.1f} mm at x {cc(hi_c)[0]:.2f} y {cc(hi_c)[1]:.2f} m; '
        f'lowest {np.nanmin(g_r) * 1000:+.1f} mm at x {cc(lo_c)[0]:.2f} y {cc(lo_c)[1]:.2f} m',
        '',
        f'Noise: per-pixel depth std median {np.nanmedian(s) * 1000:.1f} mm; cell-mean noise median '
        f'{np.nanmedian(g_se) * 1000:.2f} mm (a lower bound: real depth error is partly correlated between '
        'neighbouring pixels and frames, so treat features under ~3-5 mm with caution)',
        f'Pixels above |z| {a.clip * 100:.0f} cm (objects, ignored): {objects.sum()}'
        + ('  <- clear the arena' if objects.sum() > 2000 else ''),
        f'Cells with no depth: {int(np.isnan(g_z).sum())} of {nx * ny}',
        '',
        'Frame: origin = bottom-left marker, x image right, y image top, z up (arena_pnp_markers.yaml).',
        'Note: the RealSense measures with ~1-2 % of range noise per pixel at 3 m; flat paper markers and a',
        'textured floor (projector on) give the best depth. Shiny or very dark spots read badly.',
    ]
    text = '\n'.join(lines)
    print(text)
    open(os.path.join(out, 'report.txt'), 'w').write(text + '\n')
    np.savez_compressed(os.path.join(out, 'flatness.npz'), height=g_z, bumps=g_r, noise=g_se, count=g_n,
                        x0=lo[0], y0=lo[1], cell=a.cell, plane=coef, R=R, t=t, depth_mean=mean, depth_std=std)
    with open(os.path.join(out, 'grid.csv'), 'w') as fh:
        fh.write('x,y,height_mm,bump_mm,noise_mm,pixels\n')
        for j in range(ny):
            for i in range(nx):
                if np.isfinite(g_z[j, i]):
                    fh.write(f'{lo[0] + (i + .5) * a.cell:.3f},{lo[1] + (j + .5) * a.cell:.3f},'
                             f'{g_z[j, i] * 1000:.2f},{g_r[j, i] * 1000:.2f},{g_se[j, i] * 1000:.3f},{g_n[j, i]}\n')

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib not available: no plots')
        return
    ext = [lo[0], hi[0], lo[1], hi[1]]

    def heat(g, title, fname, diverging=True, label='mm'):
        v = g * 1000
        fig, ax = plt.subplots(figsize=(9, 7))
        if diverging:
            lim = min(float(np.nanmax(np.abs(v))), 50.0)
            im = ax.imshow(v, origin='lower', extent=ext, cmap='RdBu_r', vmin=-lim, vmax=lim)
        else:
            im = ax.imshow(v, origin='lower', extent=ext, cmap='viridis')
        for i, p in zip(used, P):
            ax.plot(p[0], p[1], 'k+', ms=12, mew=2)
            ax.annotate(f'id {i}', (p[0], p[1]), textcoords='offset points', xytext=(6, 6), fontsize=9)
        ax.set_xlabel('x, image right [m]')
        ax.set_ylabel('y, image top [m]')
        ax.set_title(title)
        ax.set_aspect('equal')
        fig.colorbar(im, ax=ax, label=label, shrink=0.8)
        fig.tight_layout()
        fig.savefig(os.path.join(out, fname), dpi=130)
        plt.close(fig)

    heat(g_z, 'Floor height vs plane through the ArUco markers (+ = higher)', 'height_vs_markers.png')
    heat(g_r, f'Bumps and dips vs best-fit floor plane (tilt {tilt_x:+.2f} / {tilt_y:+.2f} deg removed)',
         'bumps.png')
    heat(g_se, 'Noise of each cell mean (lower = more trustworthy)', 'noise.png', diverging=False)
    if n.last_color is not None:
        cv2.imwrite(os.path.join(out, 'color.png'), n.last_color)
    print(f'Plots: {out}/height_vs_markers.png, bumps.png, noise.png (and color.png)')


if __name__ == '__main__':
    main()
