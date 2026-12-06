import datetime
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from whycode_interfaces.msg import MarkerArray

_WS_SRC = next((p for p in ('/ws/src/drona_swarm', '/ws/src')
                if os.path.isdir(os.path.join(p, 'cam_testing'))), '/ws/src')


class WhycodeYawCalib(Node):
    def __init__(self):
        super().__init__('whycode_yaw_calib')
        self.declare_parameter('topic', '/whycode_node/markers')
        self.declare_parameter('duration', 3.0)
        self.declare_parameter(
            'out_file', os.path.join(_WS_SRC, 'magis_ros_controller', 'config', 'marker_yaw_refs.yaml'))
        self.declare_parameter('max_spread_deg', 3.0)
        self.declare_parameter('timeout', 20.0)
        self.timeout = float(self.get_parameter('timeout').value)
        self.out_file = str(self.get_parameter('out_file').value)
        self.max_spread = float(self.get_parameter('max_spread_deg').value)
        self.duration = float(self.get_parameter('duration').value)
        topic = self.get_parameter('topic').value
        self.samples = {}
        self.t0 = None
        self.done = False
        self.create_subscription(MarkerArray, topic, self.cb, qos_profile_sensor_data)
        self.get_logger().info(f'Collecting Marker.angle on {topic} for {self.duration:.1f} s ...')

    def cb(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            self.t0 = now
        if now - self.t0 > self.duration:
            self.done = True
            return
        for m in msg.markers:
            if math.isfinite(m.angle):
                self.samples.setdefault(int(m.id), []).append(float(m.angle))

    def report(self):
        if not self.samples:
            print('No markers received. Is whycode_node running and identify: true?')
            return
        new = {}
        for mid in sorted(self.samples):
            a = self.samples[mid]
            sn, cs = sum(map(math.sin, a)), sum(map(math.cos, a))
            mean = math.atan2(sn, cs)
            r = math.hypot(sn, cs) / len(a)
            spread = math.degrees(math.sqrt(max(0.0, -2.0 * math.log(max(r, 1e-9)))))
            ok = spread < self.max_spread
            print(f'ID {mid:2d}: {len(a):4d} frames  ref {mean:+.4f} rad ({math.degrees(mean):+.1f} deg)  '
                  f'spread {spread:.1f} deg  ' + ('saved' if ok else
                  'NOT saved: noisy, check marker flat / lighting / ID decode'))
            if ok:
                new[mid] = (mean, spread)
        if not new:
            return
        entries = self.read_file()
        today = datetime.date.today().isoformat()
        for mid, (mean, spread) in new.items():
            entries[mid] = (mean, f'{today}, {len(self.samples[mid])} frames, spread {spread:.1f} deg')
        os.makedirs(os.path.dirname(self.out_file) or '.', exist_ok=True)
        with open(self.out_file, 'w') as fh:
            fh.write('# Raw WhyCode Marker.angle [rad] with the drone nose toward the image top, per\n'
                     '# marker ID. Written by `ros2 run magis_ros_controller whycode_yaw_calib`;\n'
                     '# state_estimator (yaw_refs_file) reads it once at start-up.\n'
                     'marker_yaw_refs:\n')
            for mid in sorted(entries):
                mean, note = entries[mid]
                fh.write(f'  {mid}: {mean:+.4f}' + (f'   # {note}' if note else '') + '\n')
        print(f'\nSaved IDs {sorted(new)} to {self.out_file} (file now has IDs {sorted(entries)})')

    def read_file(self):
        entries = {}
        if not os.path.isfile(self.out_file):
            return entries
        with open(self.out_file) as fh:
            for line in fh:
                body, _, note = line.partition('#')
                key, sep, val = body.strip().partition(':')
                if sep and key.strip().lstrip('-').isdigit() and val.strip():
                    entries[int(key)] = (float(val), note.strip())
        return entries


def main(args=None):
    rclpy.init(args=args)
    node = WhycodeYawCalib()
    try:
        start = time.monotonic()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.t0 is None and time.monotonic() - start > node.timeout:
                print(f'No marker seen in {node.timeout:.0f} s: is the drone under the camera, '
                      'whycode_node running, identify: true?')
                break
        node.report()
    except KeyboardInterrupt:
        node.report()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
