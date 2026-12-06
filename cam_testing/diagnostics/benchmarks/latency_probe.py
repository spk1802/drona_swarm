#!/usr/bin/env python3
"""Measure where the time goes between the camera and the WhyCon result.

Needs whycon_detect.launch.py running. whycode_node copies each image's header into its MarkerArray, so the
same stamp identifies one frame at every stage:

    capture --[A]--> image arrives here --[B]--> markers arrive here
    A = image arrival - header.stamp   camera/USB/driver/DDS delivery        (stamp is the camera's frame timestamp)
    B = markers arrival - image arrival  WhyCon (incl. its queue) + DDS
    A+B = end to end, camera timestamp -> detection available

    python3 latency_probe.py                 # 20 s, colour stream
    python3 latency_probe.py --seconds 60 --image-topic /camera/camera/color/image_raw

Notes
 * This probe is one more subscriber, so it sees roughly what whycode_node sees, plus a little extra copy cost.
 * The RealSense stamp is (about) mid-exposure on the camera clock mapped to system time. Exposure time and the
   sensor readout before the stamp are NOT included: add about half the exposure time for photon-to-result.
 * If A is negative or tens of ms *below* the frame period, the camera clock is not synced to the system clock
   (global time off): then only B is trustworthy.
"""
import argparse
import statistics as st
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from whycode_interfaces.msg import MarkerArray


def pct(v, p):
    v = sorted(v)
    return v[min(len(v) - 1, int(p / 100 * len(v)))]


def line(name, v):
    if not v:
        return f'{name:<34} no data'
    return (f'{name:<34} mean {st.mean(v):6.1f}  median {st.median(v):6.1f}  p95 {pct(v, 95):6.1f}  '
            f'max {max(v):6.1f}  ms')


class Probe(Node):
    def __init__(self, a):
        super().__init__('latency_probe')
        self.img_rx = {}
        self.A, self.B, self.E, self.dt = [], [], [], []
        self.last_stamp = None
        self.n_img = self.n_mk = 0
        self.create_subscription(Image, a.image_topic, self.on_img, qos_profile_sensor_data)
        self.create_subscription(MarkerArray, a.markers_topic, self.on_mk, 10)

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def on_img(self, m):
        t = self.now_ns()
        s = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        self.n_img += 1
        self.img_rx[s] = t
        self.A.append((t - s) / 1e6)
        if self.last_stamp is not None:
            self.dt.append((s - self.last_stamp) / 1e6)
        self.last_stamp = s
        if len(self.img_rx) > 300:
            self.img_rx.pop(next(iter(self.img_rx)))

    def on_mk(self, m):
        t = self.now_ns()
        s = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        self.n_mk += 1
        rx = self.img_rx.get(s)
        if rx is not None:
            self.B.append((t - rx) / 1e6)
            self.E.append((t - s) / 1e6)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seconds', type=float, default=20.0)
    p.add_argument('--image-topic', default='/camera/camera/color/image_raw')
    p.add_argument('--markers-topic', default='/whycode_node/markers')
    a = p.parse_args()

    rclpy.init()
    n = Probe(a)
    t_end = time.time() + a.seconds
    while rclpy.ok() and time.time() < t_end:
        rclpy.spin_once(n, timeout_sec=0.05)
    n.destroy_node()
    rclpy.shutdown()

    print(f'\nframes {n.n_img} ({n.n_img / a.seconds:.1f} fps), marker msgs {n.n_mk}, matched {len(n.E)}')
    if n.n_img == 0:
        raise SystemExit(f'No images on {a.image_topic}. Is the camera launch running?')
    if n.n_mk == 0:
        print(f'No messages on {a.markers_topic}. Is whycode_node running (whycon_detect.launch.py)?')
    print(line('frame interval', n.dt))
    print(line('A  capture -> image arrival', n.A))
    print(line('B  image arrival -> WhyCon result', n.B))
    print(line('A+B end to end (stamp -> result)', n.E))
    if n.dt and st.mean(n.dt) > 0:
        print(f'\nframe period {st.mean(n.dt):.1f} ms is a floor you cannot go below at this fps; '
              f'a new frame adds on average half of it as waiting time.')
    if n.A and min(n.A) < 0:
        print('WARNING: negative A: camera timestamps are ahead of the system clock (clock not synced). Trust B only.')
    dropped = n.n_img - len(n.E)
    if n.n_mk and dropped > 0.05 * n.n_img:
        print(f'WARNING: {dropped} frames produced no result: WhyCon cannot keep up with the camera rate.')


if __name__ == '__main__':
    main()
