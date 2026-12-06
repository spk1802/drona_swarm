#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Int16MultiArray
from actuator_msgs.msg import Actuators
from whycode_interfaces.msg import MarkerArray


def euler_from_quaternion(x, y, z, w):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class PlutoOuterLoopPID(Node):
    def __init__(self):
        super().__init__('pluto_outer_loop_pid')

        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = 0.80
        self.target_yaw = 0.0
        self.declare_parameter('use_state_estimate', True)
        self.declare_parameter('state_estimate_timeout', 0.25)
        self.use_state_estimate = self.get_parameter('use_state_estimate').value
        self.state_estimate_timeout = self.get_parameter('state_estimate_timeout').value
        self.last_state_estimate_time = None

        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_z = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.prev_x = None
        self.prev_y = None
        self.prev_z = None
        self.prev_xy_time = None
        self.prev_z_time = None

        self.kp_xy = 180.0
        self.ki_xy = 8.0
        self.kd_xy = 220.0
        self.int_x = 0.0
        self.int_y = 0.0

        self.hover_throttle = 1525.0
        self.kp_z = 260.0
        self.ki_z = 35.0
        self.kd_z = 190.0
        self.int_z = 0.0

        self.kp_yaw = 150.0

        self.create_subscription(MarkerArray, '/whycode_node/markers', self.whycode_cb, 10)
        self.create_subscription(LaserScan, '/pluto/tof', self.tof_cb, 10)
        self.create_subscription(Imu, '/pluto/imu', self.imu_cb, 10)
        self.create_subscription(
            Odometry, '/pluto/state_estimate', self.state_estimate_cb, 10)

        self.rc_pub = self.create_publisher(Int16MultiArray, '/pluto/rc_cmd', 10)

        self.create_timer(0.02, self.control_loop)
        self.get_logger().info('Outer-Loop WhyCon + ToF Stabilizer Started (Target Z = 0.80m)')

    def has_fresh_state_estimate(self):
        if not self.use_state_estimate or self.last_state_estimate_time is None:
            return False
        now = self.get_clock().now().nanoseconds * 1e-9
        return now - self.last_state_estimate_time <= self.state_estimate_timeout

    def state_estimate_cb(self, msg: Odometry):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        self.curr_z = msg.pose.pose.position.z
        self.vx = msg.twist.twist.linear.x
        self.vy = msg.twist.twist.linear.y
        self.vz = msg.twist.twist.linear.z
        q = msg.pose.pose.orientation
        self.roll, self.pitch, self.yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        self.last_state_estimate_time = self.get_clock().now().nanoseconds * 1e-9

    def imu_cb(self, msg: Imu):
        if self.has_fresh_state_estimate():
            return
        q = msg.orientation
        self.roll, self.pitch, self.yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)

    def tof_cb(self, msg: LaserScan):
        if self.has_fresh_state_estimate():
            return
        if len(msg.ranges) > 0 and math.isfinite(msg.ranges[0]):
            raw_dist = msg.ranges[0]
            z_meas = raw_dist * math.cos(self.roll) * math.cos(self.pitch)
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.prev_z is not None and (now - self.prev_z_time) > 1e-4:
                dt = now - self.prev_z_time
                raw_vz = (z_meas - self.prev_z) / dt
                self.vz = 0.3 * raw_vz + 0.7 * self.vz
            self.curr_z = z_meas
            self.prev_z = z_meas
            self.prev_z_time = now

    def whycode_cb(self, msg: MarkerArray):
        if self.has_fresh_state_estimate():
            return
        if len(msg.markers) == 0:
            return
        m = msg.markers[0]

        world_x = m.position.position.z
        world_y = -m.position.position.y

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.prev_x is not None and (now - self.prev_xy_time) > 1e-4:
            dt = now - self.prev_xy_time
            raw_vx = (world_x - self.prev_x) / dt
            raw_vy = (world_y - self.prev_y) / dt
            self.vx = 0.25 * raw_vx + 0.75 * self.vx
            self.vy = 0.25 * raw_vy + 0.75 * self.vy

        self.curr_x = world_x
        self.curr_y = world_y
        self.prev_x = world_x
        self.prev_y = world_y
        self.prev_xy_time = now

    def control_loop(self):
        dt = 0.02
        err_x_w = self.target_x - self.curr_x
        err_y_w = self.target_y - self.curr_y
        err_z = self.target_z - self.curr_z

        cos_y = math.cos(self.yaw)
        sin_y = math.sin(self.yaw)
        err_x_body = cos_y * err_x_w + sin_y * err_y_w
        err_y_body = -sin_y * err_x_w + cos_y * err_y_w
        vx_body = cos_y * self.vx + sin_y * self.vy
        vy_body = -sin_y * self.vx + cos_y * self.vy

        self.int_x = max(-0.5, min(0.5, self.int_x + err_x_body * dt))
        self.int_y = max(-0.5, min(0.5, self.int_y + err_y_body * dt))
        self.int_z = max(-1.0, min(1.0, self.int_z + err_z * dt))

        rc_pitch = 1500.0 + (self.kp_xy * err_x_body + self.ki_xy * self.int_x - self.kd_xy * vx_body)
        rc_roll = 1500.0 - (self.kp_xy * err_y_body + self.ki_xy * self.int_y - self.kd_xy * vy_body)
        rc_throttle = self.hover_throttle + (self.kp_z * err_z + self.ki_z * self.int_z - self.kd_z * self.vz)

        err_yaw = math.atan2(math.sin(self.target_yaw - self.yaw), math.cos(self.target_yaw - self.yaw))
        rc_yaw = 1500.0 + (self.kp_yaw * err_yaw)

        rc_roll = int(max(1250, min(1750, rc_roll)))
        rc_pitch = int(max(1250, min(1750, rc_pitch)))
        rc_yaw = int(max(1300, min(1700, rc_yaw)))
        rc_throttle = int(max(1100, min(1950, rc_throttle)))

        msg = Int16MultiArray()
        msg.data = [rc_roll, rc_pitch, rc_yaw, rc_throttle]
        self.rc_pub.publish(msg)


class SimPrimusV5InnerLoop(Node):
    def __init__(self):
        super().__init__('sim_primus_v5_inner_loop')
        self.rc_roll = 1500
        self.rc_pitch = 1500
        self.rc_yaw = 1500
        self.rc_throttle = 1000

        self.create_subscription(Int16MultiArray, '/pluto/rc_cmd', self.rc_cb, 10)
        self.create_subscription(Imu, '/pluto/imu', self.imu_cb, 10)
        self.motor_pub = self.create_publisher(Actuators, '/pluto/command/motor_speed', 10)

    def rc_cb(self, msg: Int16MultiArray):
        if len(msg.data) >= 4:
            self.rc_roll, self.rc_pitch, self.rc_yaw, self.rc_throttle = msg.data[:4]

    def imu_cb(self, msg: Imu):
        q = msg.orientation
        roll, pitch, _ = euler_from_quaternion(q.x, q.y, q.z, q.w)
        gx = msg.angular_velocity.x
        gy = msg.angular_velocity.y
        gz = msg.angular_velocity.z

        max_angle = 0.436
        des_roll = ((self.rc_roll - 1500.0) / 500.0) * max_angle
        des_pitch = ((self.rc_pitch - 1500.0) / 500.0) * max_angle
        des_yaw_rate = -((self.rc_yaw - 1500.0) / 500.0) * 2.0

        kp_ang = 1800.0
        kd_rate = 320.0
        kp_yaw_rate = 400.0

        u_roll = kp_ang * (des_roll - roll) - kd_rate * gx
        u_pitch = kp_ang * (des_pitch - pitch) - kd_rate * gy
        u_yaw = kp_yaw_rate * (des_yaw_rate - gz)

        if self.rc_throttle < 1050:
            self.publish_motors([0.0, 0.0, 0.0, 0.0])
            return

        base_omega = 408.0 + (self.rc_throttle - 1525.0) * 0.75

        w0 = base_omega - u_pitch - u_roll - u_yaw
        w1 = base_omega + u_pitch + u_roll - u_yaw
        w2 = base_omega - u_pitch + u_roll + u_yaw
        w3 = base_omega + u_pitch - u_roll + u_yaw

        motors = [max(0.0, min(2500.0, w)) for w in (w0, w1, w2, w3)]
        self.publish_motors(motors)

    def publish_motors(self, speeds):
        act = Actuators()
        act.velocity = speeds
        self.motor_pub.publish(act)


def main(args=None):
    rclpy.init(args=args)
    outer_node = PlutoOuterLoopPID()
    inner_node = SimPrimusV5InnerLoop()
    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(outer_node)
    executor.add_node(inner_node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        outer_node.destroy_node()
        inner_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
