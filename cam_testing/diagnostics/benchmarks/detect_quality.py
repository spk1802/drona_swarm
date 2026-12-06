#!/usr/bin/env python3
"""How good is the WhyCon detection at the current camera resolution / fps? (markers should stay still)

Run with whycon_detect.launch.py up and the markers fixed in view:
    python3 detect_quality.py --seconds 20
    python3 detect_quality.py --seconds 20 --expect 3          # number of physical markers you placed

Detections are grouped by image position (a still marker stays within --radius px), so an id that flips
between frames still counts as ONE marker. Per marker it prints:
  seen %      frames in which the marker was found (misses = lost detections)
  id stable % share of its detections that carry its most common id (low = decoding is unreliable)
  ids         all ids it was reported with
  size px     marker size reported by WhyCon (how many pixels you really have on it)
  jitter      std dev of the position (u,v in px; x,y,z in mm) = noise of the measurement
Compare these across resolutions/fps; pick the lowest-latency setting where seen % ~ 100 and id stable % ~ 100.
"""
import argparse
import statistics as st
from collections import Counter

import rclpy
from rclpy.node import Node
from whycode_interfaces.msg import MarkerArray


class Q(Node):
    def __init__(self, radius, topic):
        super().__init__('detect_quality')
        self.radius = radius
        self.clusters = []
        self.frames = 0
        self.create_subscription(MarkerArray, topic, self.cb, 10)

    def cb(self, m):
        self.frames += 1
        for k in m.markers:
            for c in self.clusters:
                if (c['u'] - k.u) ** 2 + (c['v'] - k.v) ** 2 <= self.radius ** 2:
                    break
            else:
                c = {'u': k.u, 'v': k.v, 'rows': []}
                self.clusters.append(c)
            p = k.position.position
            c['rows'].append((self.frames, k.id, k.u, k.v, p.x, p.y, p.z, k.size))
            n = len(c['rows'])
            c['u'] += (k.u - c['u']) / n
            c['v'] += (k.v - c['v']) / n


def sd(v):
    return st.pstdev(v) if len(v) > 1 else 0.0


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('--seconds', type=float, default=20)
    a.add_argument('--radius', type=float, default=25, help='px: detections closer than this are the same marker')
    a.add_argument('--expect', type=int, default=None, help='number of markers physically in view')
    a.add_argument('--topic', default='/whycode_node/markers')
    a = a.parse_args()

    rclpy.init()
    n = Q(a.radius, a.topic)
    import time
    t_end = time.time() + a.seconds
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    n.destroy_node()
    rclpy.shutdown()

    print(f'\n{n.frames} frames in {a.seconds:.0f} s ({n.frames / a.seconds:.1f} fps), {len(n.clusters)} marker(s) found')
    if a.expect is not None and len(n.clusters) != a.expect:
        print(f'WARNING: expected {a.expect} markers, found {len(n.clusters)} distinct positions '
              f'(more = false detections or a moving marker; fewer = misses)')
    print(f"{'u,v px':>12} {'seen %':>7} {'id stab %':>10} {'size px':>8} {'jit u,v px':>11} {'jit x,y,z mm':>16}  ids")
    for c in sorted(n.clusters, key=lambda c: c['u']):
        r = c['rows']
        ids = Counter(x[1] for x in r)
        top = ids.most_common(1)[0][1]
        pos = list(zip(*[(x[4], x[5], x[6]) for x in r]))
        print(f"{c['u']:>5.0f},{c['v']:<6.0f} {100 * len(r) / n.frames:>7.1f} {100 * top / len(r):>10.1f} "
              f"{st.mean(x[7] for x in r):>8.0f} {sd([x[2] for x in r]):>5.2f},{sd([x[3] for x in r]):<5.2f} "
              f"{1000 * sd(pos[0]):>5.1f},{1000 * sd(pos[1]):>5.1f},{1000 * sd(pos[2]):>5.1f}  {dict(ids)}")


if __name__ == '__main__':
    main()
