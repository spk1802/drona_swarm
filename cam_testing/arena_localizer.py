#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from whycode_interfaces.msg import MarkerArray


class ArenaLocalizer(Node):
    def __init__(self):
        super().__init__('arena_localizer')
        self.ids = [int(i) for i in self.declare_parameter('drone_ids', [1, 2, 3, 4]).value]
        self.frame_id = self.declare_parameter('frame_id', 'arena').value
        self.off = (float(self.declare_parameter('offset_x', 0.0).value),
                    float(self.declare_parameter('offset_y', 0.0).value))
        self.sign_z = float(self.declare_parameter('sign_z', -1.0).value)
        self.timeout = float(self.declare_parameter('lost_timeout', 0.5).value)
        self.pubs = {i: self.create_publisher(PoseStamped, f'/drone_{i}/pose', 1) for i in self.ids}
        self.last_seen = {i: None for i in self.ids}
        self.was_lost = {i: True for i in self.ids}
        self.create_subscription(MarkerArray, '/whycode_node/markers', self.on_markers, 1)
        self.create_timer(0.5, self.check_lost)
        self.get_logger().info(f'Tracking drone ids {self.ids}')

    def on_markers(self, msg):
        now = self.get_clock().now()
        for m in msg.markers:
            pub = self.pubs.get(m.id)
            if pub is None:
                continue
            ps = PoseStamped()
            ps.header.stamp = msg.header.stamp
            ps.header.frame_id = self.frame_id
            ps.pose = m.position
            ps.pose.position.x += self.off[0]
            ps.pose.position.y += self.off[1]
            ps.pose.position.z *= self.sign_z
            pub.publish(ps)
            self.last_seen[m.id] = now
            if self.was_lost[m.id]:
                self.get_logger().info(f'drone {m.id} found')
                self.was_lost[m.id] = False

    def check_lost(self):
        now = self.get_clock().now()
        for i, t in self.last_seen.items():
            if t is not None and not self.was_lost[i] and (now - t).nanoseconds * 1e-9 > self.timeout:
                self.get_logger().warn(f'drone {i} LOST')
                self.was_lost[i] = True


def main():
    rclpy.init()
    node = ArenaLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
