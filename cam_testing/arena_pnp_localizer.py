#!/usr/bin/env python3
import os

import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo
from whycode_interfaces.msg import MarkerArray

HERE = os.path.dirname(os.path.realpath(__file__))


class ArenaPnpLocalizer(Node):
    def __init__(self):
        super().__init__('arena_pnp_localizer')
        calib = self.declare_parameter('calib', os.path.join(HERE, 'arena_pnp.yaml')).value
        self.mode = self.declare_parameter('height_mode', 'range').value
        self.plane_h = float(self.declare_parameter('plane_height', 0.0).value)
        self.do_print = bool(self.declare_parameter('print', False).value)
        in_topic = self.declare_parameter('input_topic', '/whycode_node/markers').value
        out_topic = self.declare_parameter('output_topic', '/whycode_node/markers_arena').value
        info_topic = self.declare_parameter('info_topic', '/camera/camera/color/camera_info').value
        if self.mode not in ('range', 'plane'):
            raise ValueError("height_mode must be 'range' or 'plane'")

        import cv2
        self.cv2 = cv2
        c = yaml.safe_load(open(calib))
        self.K = np.array(c['K'], float)
        self.D = np.array(c['D'], float)
        self.R, _ = cv2.Rodrigues(np.array(c['rvec'], float))
        self.C = np.array(c['camera_position'], float)
        if self.C[2] <= 0:
            raise SystemExit(f'{calib}: camera height {self.C[2]:.2f} m is below the floor, so the marker layout '
                             'used for this calibration was mirrored (z would point down). Fix '
                             'arena_pnp_markers.yaml and rerun arena_pnp_calibrate.py.')
        self.scale = float(self.declare_parameter('range_scale', float(c.get('range_scale', 1.0))).value)
        self.z_offset = float(self.declare_parameter('z_offset', float(c.get('z_offset', 0.0))).value)
        self.size = (int(c['image_width']), int(c['image_height']))
        self.size_checked = False
        self.get_logger().info(
            f'{calib}: camera at ({self.C[0]:.2f}, {self.C[1]:.2f}, {self.C[2]:.2f}) m, '
            f'reprojection {c.get("reprojection_rms_px", float("nan")):.2f} px, range_scale {self.scale:.3f}, '
            f'z_offset {self.z_offset:+.3f} m, height_mode {self.mode}')

        self.pub = self.create_publisher(MarkerArray, out_topic, 10)
        self.create_subscription(MarkerArray, in_topic, self.cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, info_topic, self.info_cb, 1)

    def info_cb(self, m):
        if not self.size_checked:
            self.size_checked = True
            if (m.width, m.height) != self.size:
                self.get_logger().error(
                    f'camera is {m.width}x{m.height} but the calibration was made at {self.size[0]}x{self.size[1]}: '
                    'use the same color_profile, or recalibrate')
            k = np.array(m.k, float).reshape(3, 3)
            if abs(k[0, 0] - self.K[0, 0]) > 0.02 * self.K[0, 0] or abs(k[0, 2] - self.K[0, 2]) > 0.02 * self.K[0, 0]:
                self.get_logger().error(
                    f'camera_info fx {k[0, 0]:.1f} cx {k[0, 2]:.1f} but the calibration used fx {self.K[0, 0]:.1f} '
                    f'cx {self.K[0, 2]:.1f}: it was made with another camera (RealSense vs webcam?). POSITIONS ARE '
                    'WRONG: rerun arena_pnp_calibrate.py with this camera')

    def to_arena(self, mk):
        n = self.cv2.undistortPoints(np.array([[[mk.u, mk.v]]], float), self.K, self.D).reshape(2)
        ray = self.R.T @ np.array([n[0], n[1], 1.0])
        ray /= np.linalg.norm(ray)
        if self.mode == 'plane':
            if abs(ray[2]) < 1e-6:
                return None
            s = (self.plane_h - self.C[2]) / ray[2]
        else:
            q = mk.position.position
            s = self.scale * float(np.linalg.norm([q.x, q.y, q.z]))
            if self.z_offset and ray[2] < -1e-6:
                s += self.z_offset / ray[2]
        return self.C + s * ray

    def cb(self, msg):
        out = MarkerArray()
        out.header = msg.header
        for mk in msg.markers:
            w = self.to_arena(mk)
            if w is None:
                continue
            mk.position.position.x, mk.position.position.y, mk.position.position.z = map(float, w)
            out.markers.append(mk)
            if self.do_print:
                print(f'id {mk.id:3d}  x {w[0]:7.3f}  y {w[1]:7.3f}  z {w[2]:6.3f}  m', flush=True)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ArenaPnpLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
