#!/usr/bin/env python3
"""Measure how accurate the calibrated arena coordinates are, against points you measured with a tape.

Run inside the container with whycon_detect.launch.py running on a calibrated arena (calib:=arena_calib.yaml):

  1. Put markers (still, one per point) at positions you measured from the arena origin (bottom-left
     corner marker = 0,0; x toward the image right, y toward the image top), and note each position's height z above the floor in metres.
  2. python3 arena_check.py --truth "0.5,0.5,0  1.5,0.5,0  2.5,2.5,0  1.0,1.0,0.5"
     (space-separated x,y,z triples in metres; z may be left out = 0)  [--seconds 10]

Each detected still marker is matched to the nearest truth point (so it also works without ids) and the script
prints the mean position, noise (std over the run), and the error per axis. Repeat at 2-3 heights (floor, drone
flying height) to see the z error and any height-dependent x/y shift (parallax). Without --truth it only prints
positions and noise.

Interpreting: noise = what you cannot calibrate away (resolution, lighting); bias (mean error) is what a better
calibration would remove. Error that grows toward the image edges = lens/tilt residuals; a constant offset =
wrong origin; error proportional to distance from origin = wrong scale (check the tape distances and
circle_diameter).
"""
import argparse
import math
import statistics as st
import time


def sd(v):
    return st.pstdev(v) if len(v) > 1 else 0.0


def cluster(samples, radius):
    """samples: list of (id, x, y, z). Group by xy position (a still marker stays within radius metres)."""
    cl = []
    for i, x, y, z in samples:
        for c in cl:
            if (c['x'] - x) ** 2 + (c['y'] - y) ** 2 <= radius ** 2:
                break
        else:
            c = {'x': x, 'y': y, 'rows': []}
            cl.append(c)
        c['rows'].append((i, x, y, z))
        n = len(c['rows'])
        c['x'] += (x - c['x']) / n
        c['y'] += (y - c['y']) / n
    return cl


def parse_truth(s):
    out = []
    for tok in s.split():
        v = [float(t) for t in tok.split(',')]
        out.append((v[0], v[1], v[2] if len(v) > 2 else 0.0))
    return out


def report(cl, frames, truth, min_seen):
    cl = [c for c in cl if len(c['rows']) >= min_seen * frames]
    cl.sort(key=lambda c: (c['x'], c['y']))
    print(f"\n{frames} frames, {len(cl)} steady marker(s)")
    hdr = f"{'id':>4} {'seen%':>6} {'x m':>8} {'y m':>8} {'z m':>8} | {'sd x,y,z mm':>16}"
    print(hdr + (" | truth x,y,z -> error x,y,z mm  (xy radial)" if truth else ''))
    errs = []
    used = set()
    for c in cl:
        r = c['rows']
        ids = [q[0] for q in r]
        mid = max(set(ids), key=ids.count)
        mx, my, mz = (st.mean(q[k] for q in r) for k in (1, 2, 3))
        line = (f"{mid:>4} {100 * len(r) / frames:>6.0f} {mx:>8.3f} {my:>8.3f} {mz:>8.3f} | "
                f"{1000 * sd([q[1] for q in r]):>4.1f},{1000 * sd([q[2] for q in r]):>4.1f},{1000 * sd([q[3] for q in r]):>4.1f}")
        if truth:
            j = min(range(len(truth)), key=lambda k: (truth[k][0] - mx) ** 2 + (truth[k][1] - my) ** 2)
            tx, ty, tz = truth[j]
            if j in used or math.hypot(tx - mx, ty - my) > 0.5:
                line += f" | no unused truth point within 0.5 m (nearest {tx},{ty},{tz})"
            else:
                used.add(j)
                e = ((mx - tx) * 1000, (my - ty) * 1000, (mz - tz) * 1000)
                errs.append(e)
                line += f" | {tx:.2f},{ty:.2f},{tz:.2f} -> {e[0]:+6.0f},{e[1]:+6.0f},{e[2]:+6.0f}  ({math.hypot(e[0], e[1]):.0f})"
        print(line)
    if errs:
        rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
        print(f"\nover {len(errs)} points: RMS error x {rms([e[0] for e in errs]):.0f} mm, y {rms([e[1] for e in errs]):.0f} mm, "
              f"z {rms([e[2] for e in errs]):.0f} mm;  mean bias x {st.mean(e[0] for e in errs):+.0f}, "
              f"y {st.mean(e[1] for e in errs):+.0f}, z {st.mean(e[2] for e in errs):+.0f} mm")
        if len(truth) > len(errs):
            print(f"{len(truth) - len(errs)} truth point(s) had no detection.")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--truth', default='', help='"x,y,z x,y,z ..." measured positions (m)')
    p.add_argument('--offset-x', type=float, default=0.0, help='arena coordinate of the WhyCon corner (0,0); same as the localizer')
    p.add_argument('--offset-y', type=float, default=0.0)
    p.add_argument('--sign-z', type=float, default=-1.0, help='-1: WhyCon z points down, so height = -z (default)')
    p.add_argument('--seconds', type=float, default=10)
    p.add_argument('--radius', type=float, default=0.05, help='m: detections closer than this are one marker')
    p.add_argument('--min-seen', type=float, default=0.3, help='ignore clusters seen in fewer than this share of frames')
    p.add_argument('--topic', default='/whycode_node/markers')
    a = p.parse_args()

    import rclpy
    from rclpy.node import Node
    from whycode_interfaces.msg import MarkerArray

    class N(Node):
        def __init__(self):
            super().__init__('arena_check')
            self.samples, self.frames = [], 0
            self.create_subscription(MarkerArray, a.topic, self.cb, 10)

        def cb(self, m):
            self.frames += 1
            for k in m.markers:
                q = k.position.position
                self.samples.append((k.id, q.x + a.offset_x, q.y + a.offset_y, a.sign_z * q.z))

    rclpy.init()
    n = N()
    t_end = time.time() + a.seconds
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    n.destroy_node()
    rclpy.shutdown()
    if n.frames == 0:
        raise SystemExit(f'No messages on {a.topic}. Is whycon_detect.launch.py running?')
    report(cluster(n.samples, a.radius), n.frames, parse_truth(a.truth) if a.truth else [], a.min_seen)


if __name__ == '__main__':
    main()
