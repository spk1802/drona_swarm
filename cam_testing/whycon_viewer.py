#!/usr/bin/env python3
import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from whycode_interfaces.msg import MarkerArray


class WhyconViewer(Node):
    def __init__(self):
        super().__init__('whycon_viewer')
        self.bridge = CvBridge()
        self.sign_z = float(self.declare_parameter('sign_z', -1.0).value)
        self.off = (float(self.declare_parameter('offset_x', 0.0).value),
                    float(self.declare_parameter('offset_y', 0.0).value))
        self.create_subscription(MarkerArray, '/whycode_node/markers', self.on_markers, 1)
        self.create_subscription(Image, '/whycode_node/debug_image', self.on_image, 1)

    def on_markers(self, msg):
        if not msg.markers:
            self.get_logger().info('no marker', throttle_duration_sec=2.0)
            return
        for m in msg.markers:
            p = m.position.position
            self.get_logger().info(
                f'id={m.id} x={p.x + self.off[0]:.3f} y={p.y + self.off[1]:.3f} z={self.sign_z * p.z:.3f} m  size={m.size}px',
                throttle_duration_sec=0.5)

    def on_image(self, msg):
        cv2.imshow('whycon', self.bridge.imgmsg_to_cv2(msg, 'bgr8'))
        if cv2.waitKey(1) & 0xFF == ord('q'):
            raise KeyboardInterrupt


def main():
    rclpy.init()
    node = WhyconViewer()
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
