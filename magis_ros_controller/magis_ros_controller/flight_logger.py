#!/usr/bin/env python3
import csv
import json
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Int16MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

from magis_ros_controller import flight_report

_WS_SRC = next((p for p in ('/ws/src/drona_swarm', '/ws/src')
                if os.path.isdir(os.path.join(p, 'cam_testing'))), '/ws/src')

FIELDS = ['t', 'mode', 'x', 'y', 'z', 'vx', 'vy', 'vz', 'sp_x', 'sp_y', 'sp_z', 'vision_ok',
          'rc_roll', 'rc_pitch', 'rc_yaw', 'rc_throttle', 'rc_aux4', 'roll', 'pitch', 'yaw']


class FlightLogger(Node):
    def __init__(self):
        super().__init__('flight_logger')
        ns = self.declare_parameter('drone_ns', 'pluto_1').value
        log_dir = self.declare_parameter('log_dir', os.path.join(_WS_SRC, 'logs', 'flights')).value
        self.target = [float(self.declare_parameter('target_x', 0.0).value),
                       float(self.declare_parameter('target_y', 0.0).value),
                       float(self.declare_parameter('target_z', 0.5).value)]
        wps = list(self.declare_parameter('waypoints', [0.0]).value)
        self.report_at_end = bool(self.declare_parameter('report', True).value)

        self.dir = os.path.join(log_dir, time.strftime('%Y%m%d-%H%M%S'))
        os.makedirs(self.dir, exist_ok=True)
        meta = {'drone_ns': ns, 'started': time.strftime('%Y-%m-%d %H:%M:%S'),
                'target_z': self.target[2], 'takeoff_point': self.target,
                'waypoints': [wps[i:i + 3] for i in range(0, len(wps) - len(wps) % 3, 3)] if len(wps) >= 3 else [],
                'frame': 'origin arena centre, +X image top, +Y image left, +Z up'}
        extra = self.declare_parameter('meta', '').value
        if extra:
            meta['launch'] = extra
        with open(os.path.join(self.dir, 'meta.json'), 'w') as fh:
            json.dump(meta, fh, indent=2)
        self.fh = open(os.path.join(self.dir, 'flight.csv'), 'w', newline='')
        self.w = csv.writer(self.fh)
        self.w.writerow(FIELDS)

        self.mode = ''
        self.sp = list(self.target)
        self.vision = float('nan')
        self.rc = [float('nan')] * 5
        self.att = [float('nan')] * 3
        self.was_airborne = False
        self.finished = False
        self.landed_at = None

        self.create_subscription(Odometry, f'/{ns}/state_estimate', self.odom_cb, 20)
        self.create_subscription(PoseStamped, f'/{ns}/setpoint', self.sp_cb, 10)
        self.create_subscription(MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref', self.ref_cb, 10)
        self.create_subscription(String, f'/{ns}/flight_mode', self.mode_cb, 10)
        self.create_subscription(Bool, f'/{ns}/state_estimate/vision_ok', self.vision_cb, 10)
        self.create_subscription(Int16MultiArray, f'/{ns}/rc_command', self.rc_cb, 10)
        self.create_subscription(Vector3Stamped, f'/{ns}/magis_attitude_deg', self.att_cb, 10)
        self.create_timer(0.5, self.check_end)
        self.get_logger().info(f'Logging /{ns} to {self.dir}')

    def sp_cb(self, m):
        p = m.pose.position
        self.sp = [p.x, p.y, p.z]

    def ref_cb(self, m):
        if m.transforms:
            t = m.transforms[0].translation
            self.sp = [t.x, t.y, t.z]

    def mode_cb(self, m):
        self.mode = m.data
        if m.data in ('TAKEOFF', 'HOLD'):
            self.was_airborne = True
        if m.data == 'LANDED' and self.was_airborne and self.landed_at is None:
            self.landed_at = time.time()

    def vision_cb(self, m):
        self.vision = 1.0 if m.data else 0.0

    def rc_cb(self, m):
        d = list(m.data)[:5]
        self.rc = d + [float('nan')] * (5 - len(d))

    def att_cb(self, m):
        self.att = [m.vector.x, m.vector.y, m.vector.z]

    def odom_cb(self, m):
        if self.finished:
            return
        p, v = m.pose.pose.position, m.twist.twist.linear
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.w.writerow([f'{t:.4f}', self.mode, f'{p.x:.4f}', f'{p.y:.4f}', f'{p.z:.4f}',
                         f'{v.x:.4f}', f'{v.y:.4f}', f'{v.z:.4f}',
                         f'{self.sp[0]:.4f}', f'{self.sp[1]:.4f}', f'{self.sp[2]:.4f}', self.vision,
                         *self.rc, *[f'{a:.2f}' for a in self.att]])
        self.fh.flush()

    def check_end(self):
        if self.landed_at is not None and not self.finished and time.time() - self.landed_at > 2.0:
            self.finish()

    def finish(self):
        if self.finished:
            return
        self.finished = True
        self.fh.close()
        self.get_logger().info(f'Flight log closed: {self.dir}/flight.csv')
        if self.report_at_end:
            try:
                flight_report.report(self.dir)
            except Exception as e:
                self.get_logger().error(f'flight_report failed ({e}); rerun: ros2 run magis_ros_controller '
                                        f'flight_report {self.dir}')


def main(args=None):
    rclpy.init(args=args)
    node = FlightLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
