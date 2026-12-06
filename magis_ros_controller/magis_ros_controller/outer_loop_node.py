#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray
from sensor_msgs.msg import LaserScan
from whycode_interfaces.msg import MarkerArray


class OuterLoopController(Node):

    def __init__(self):
        super().__init__('outer_loop_controller')

        self.declare_parameter('target_x', 0.0)
        self.declare_parameter('target_y', 0.0)
        self.declare_parameter('target_z', 1.0)

        self.declare_parameter('sign_x', 1.0)
        self.declare_parameter('sign_y', 1.0)

        self.declare_parameter('marker_id', -1)
        self.declare_parameter('frame', 'sim')
        self.declare_parameter('arena_offset_x', 0.0)
        self.declare_parameter('arena_offset_y', 0.0)
        self.declare_parameter('arena_sign_z', -1.0)

        self.target_x = self.get_parameter('target_x').value
        self.target_y = self.get_parameter('target_y').value
        self.target_z = self.get_parameter('target_z').value
        self.sign_x = self.get_parameter('sign_x').value
        self.sign_y = self.get_parameter('sign_y').value
        self.marker_id = self.get_parameter('marker_id').value
        self.frame = self.get_parameter('frame').value
        self.arena_offset_x = self.get_parameter('arena_offset_x').value
        self.arena_offset_y = self.get_parameter('arena_offset_y').value
        self.arena_sign_z = self.get_parameter('arena_sign_z').value

        self.camera_mount_height = 3.0

        self.cur_x = 0.0
        self.cur_y = 0.0
        self.cur_z = 0.0
        self.whycon_z = 0.0

        self.vel_x = 0.0
        self.vel_y = 0.0
        self.vel_z = 0.0

        self.prev_x = 0.0
        self.prev_y = 0.0
        self.prev_z = 0.0

        self.last_whycon_time = None
        self.marker_detected = False

        self.kp_xy = 95.0
        self.ki_xy = 8.0
        self.kd_xy = 65.0

        self.kp_z = 160.0
        self.ki_z = 25.0
        self.kd_z = 90.0

        self.ix = 0.0
        self.iy = 0.0
        self.iz = 0.0

        self.whycon_sub = self.create_subscription(
            MarkerArray, '/whycode_node/markers', self.whycon_callback, 10
        )
        self.tof_sub = self.create_subscription(
            LaserScan, '/pluto/tof', self.tof_callback, 10
        )

        self.rc_pub = self.create_publisher(Int16MultiArray, '/pluto/rc_command', 10)

        self.dt = 0.04
        self.timer = self.create_timer(self.dt, self.control_loop)

        self.get_logger().info(
            f"Outer Loop Ready! Target Hover: X={self.target_x:.2f}m, Y={self.target_y:.2f}m, Z={self.target_z:.2f}m"
        )

    def whycon_callback(self, msg: MarkerArray):
        if len(msg.markers) == 0:
            return

        if self.marker_id < 0:
            marker = msg.markers[0]
        else:
            marker = next((m for m in msg.markers if m.id == self.marker_id), None)
            if marker is None:
                return
        m_pos = marker.position.position

        if self.frame == 'arena':
            alpha_pos = 0.7
            self.cur_x = alpha_pos * (self.sign_x * (m_pos.x + self.arena_offset_x)) + (1.0 - alpha_pos) * self.cur_x
            self.cur_y = alpha_pos * (self.sign_y * (m_pos.y + self.arena_offset_y)) + (1.0 - alpha_pos) * self.cur_y
            self.whycon_z = max(0.0, self.arena_sign_z * m_pos.z)
            self.last_whycon_time = self.get_clock().now().nanoseconds * 1e-9
            self.marker_detected = True
            return

        raw_x = self.sign_x * m_pos.z
        raw_y = self.sign_y * m_pos.y
        self.whycon_z = max(0.0, self.camera_mount_height - m_pos.x)

        alpha_pos = 0.7
        self.cur_x = alpha_pos * raw_x + (1.0 - alpha_pos) * self.cur_x
        self.cur_y = alpha_pos * raw_y + (1.0 - alpha_pos) * self.cur_y

        self.last_whycon_time = self.get_clock().now().nanoseconds * 1e-9
        self.marker_detected = True

    def tof_callback(self, msg: LaserScan):
        if len(msg.ranges) > 0:
            r = msg.ranges[0]
            if math.isfinite(r) and r >= msg.range_min:
                self.cur_z = 0.7 * r + 0.3 * self.cur_z
            else:
                self.cur_z = self.whycon_z

    def control_loop(self):
        now = self.get_clock().now().nanoseconds * 1e-9

        if not self.marker_detected or self.last_whycon_time is None:
            return

        if (now - self.last_whycon_time) > 0.5:
            self.get_logger().warn("WhyCon Marker Lost! Descending safely...", throttle_duration_sec=1.0)
            cmd_msg = Int16MultiArray()
            cmd_msg.data = [1500, 1500, 1500, 1420, 1500]
            self.rc_pub.publish(cmd_msg)
            return

        raw_vx = (self.cur_x - self.prev_x) / self.dt
        raw_vy = (self.cur_y - self.prev_y) / self.dt
        raw_vz = (self.cur_z - self.prev_z) / self.dt

        self.vel_x = 0.6 * self.vel_x + 0.4 * raw_vx
        self.vel_y = 0.6 * self.vel_y + 0.4 * raw_vy
        self.vel_z = 0.6 * self.vel_z + 0.4 * raw_vz

        self.prev_x = self.cur_x
        self.prev_y = self.cur_y
        self.prev_z = self.cur_z

        ex = self.target_x - self.cur_x
        ey = self.target_y - self.cur_y
        ez = self.target_z - self.cur_z

        self.ix = float(np.clip(self.ix + ex * self.dt, -0.3, 0.3))
        self.iy = float(np.clip(self.iy + ey * self.dt, -0.3, 0.3))
        self.iz = float(np.clip(self.iz + ez * self.dt, -0.4, 0.4))

        u_pitch = (self.kp_xy * ex) + (self.ki_xy * self.ix) - (self.kd_xy * self.vel_x)
        u_roll  = -((self.kp_xy * ey) + (self.ki_xy * self.iy) - (self.kd_xy * self.vel_y))
        u_thrust = (self.kp_z * ez) + (self.ki_z * self.iz) - (self.kd_z * self.vel_z)

        rc_pitch = int(np.clip(1500 + u_pitch, 1380, 1620))
        rc_roll  = int(np.clip(1500 + u_roll, 1380, 1620))
        rc_throttle = int(np.clip(1525 + u_thrust, 1300, 1750))
        rc_yaw = 1500
        rc_aux4 = 1500

        cmd_msg = Int16MultiArray()
        cmd_msg.data = [rc_roll, rc_pitch, rc_yaw, rc_throttle, rc_aux4]
        self.rc_pub.publish(cmd_msg)

        self.get_logger().info(
            f"Pos: [{self.cur_x:+.2f}, {self.cur_y:+.2f}, {self.cur_z:.2f}]m | "
            f"RC: [R:{rc_roll} P:{rc_pitch} T:{rc_throttle}]",
            throttle_duration_sec=0.5
        )


def main(args=None):
    rclpy.init(args=args)
    node = OuterLoopController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        disarm_msg = Int16MultiArray()
        disarm_msg.data = [1500, 1500, 1500, 1000, 1000]
        node.rc_pub.publish(disarm_msg)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
