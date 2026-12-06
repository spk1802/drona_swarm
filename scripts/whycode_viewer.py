#!/usr/bin/env python3
import argparse

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from whycode_interfaces.msg import MarkerArray


class WhycodeViewer(Node):
    def __init__(self, camera_height, show):
        super().__init__('whycode_viewer')
        self.camera_height = camera_height
        self.bridge = CvBridge()
        self.create_subscription(MarkerArray, '/whycode_node/markers', self.on_markers, 1)
        if show:
            self.create_subscription(Image, '/whycode_node/debug_image', self.on_image, 1)

    def on_markers(self, msg):
        if not msg.markers:
            self.get_logger().info('no marker', throttle_duration_sec=2.0)
            return
        for m in msg.markers:
            p = m.position.position
            self.get_logger().info(
                f'id={m.id} cam x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} m | '
                f'world X={p.z:+.3f} Y={p.y:+.3f} Z={self.camera_height - p.x:+.3f} m | '
                f'size={m.size}px', throttle_duration_sec=0.5)

    def on_image(self, msg):
        cv2.imshow('whycode', self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise KeyboardInterrupt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera-height', type=float, default=2.86,
                    help='lens height above the floor [m] (hardware.yaml camera_height)')
    ap.add_argument('--no-window', action='store_true', help='print only')
    args = ap.parse_args()
    rclpy.init()
    node = WhycodeViewer(args.camera_height, not args.no_window)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
