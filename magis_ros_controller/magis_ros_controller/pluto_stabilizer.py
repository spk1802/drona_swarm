#!/usr/bin/env python3

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, Float64MultiArray, Int16MultiArray, String

from magis_ros_controller import magis_model as mm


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


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


WAIT_LOCK = 'WAIT_LOCK'
TAKEOFF = 'TAKEOFF'
HOLD = 'HOLD'
LAND = 'LAND'
LANDED = 'LANDED'


class PlutoOuterLoopPID(Node):

    def __init__(self, node_name='pluto_outer_loop_pid'):
        super().__init__(node_name)

        params = {
            'drone_ns': 'pluto_1',
            'target_x': 0.0,
            'target_y': 0.0,
            'target_z': 0.80,
            'target_yaw': 0.0,
            'state_estimate_timeout': 0.5,
            'vision_loss_timeout': 0.5,
            'lock_settle_time': 1.0,
            'arm_hold_time': 0.0,
            'takeoff_speed': 0.4,
            'land_speed': 0.35,
            'land_disarm_height': 0.07,
            'land_timeout': 10.0,
            'auto_resume': False,
            'kp_xy': 200.0, 'ki_xy': 12.0, 'kd_xy': 200.0,
            'int_limit_xy': 1.0, 'int_limit_z': 1.5,
            'angle_scale_deg_per_rc': 0.08,
            'max_tilt_rc': 250.0,
            'kp_z': 1.0, 'ki_z': 0.05, 'kd_z': 0.0,
            'max_climb': 0.4, 'max_descent': 0.3,
            'throttle_mode': 'climb_rate',
            'hover_throttle': 1500.0,
            'throttle_min': 1275.0,
            'throttle_max': 1825.0,
            'kp_yaw': 0.0,
            'max_yaw_rc': 150.0,
            'yaw_deadband_deg': 0.0,
            'yaw_slew_rc_per_s': 0.0,
            'hold_takeoff_yaw': False,
            'rc_roll_offset': 0.0,
            'rc_pitch_offset': 0.0,
            'land_with_fc_command': True,
            'auto_takeoff': True,
            'takeoff_ref_z': 0.03,
            'ff_timeout': 0.2,
            'use_ff_accel': True,
        }
        for name, value in params.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self.drone_ns = p('drone_ns').strip('/')
        self.target_x = float(p('target_x'))
        self.target_y = float(p('target_y'))
        self.target_z = float(p('target_z'))
        self.target_yaw = float(p('target_yaw'))
        self.state_estimate_timeout = float(p('state_estimate_timeout'))
        self.vision_loss_timeout = float(p('vision_loss_timeout'))
        self.lock_settle_time = float(p('lock_settle_time'))
        self.arm_hold_time = float(p('arm_hold_time'))
        self.takeoff_speed = float(p('takeoff_speed'))
        self.land_speed = float(p('land_speed'))
        self.land_disarm_height = float(p('land_disarm_height'))
        self.land_timeout = float(p('land_timeout'))
        self.auto_resume = bool(p('auto_resume'))
        self.hover_throttle = float(p('hover_throttle'))
        self.max_tilt_rc = float(p('max_tilt_rc'))
        self.angle_scale = float(p('angle_scale_deg_per_rc'))
        self.max_climb = float(p('max_climb'))
        self.max_descent = float(p('max_descent'))
        self.throttle_mode = p('throttle_mode')
        self.throttle_min = float(p('throttle_min'))
        self.throttle_max = float(p('throttle_max'))
        self.max_yaw_rc = float(p('max_yaw_rc'))
        self.yaw_deadband = math.radians(float(p('yaw_deadband_deg')))
        self.yaw_slew = float(p('yaw_slew_rc_per_s'))
        self.hold_takeoff_yaw = bool(p('hold_takeoff_yaw'))
        self.rc_roll_offset = float(p('rc_roll_offset'))
        self.rc_pitch_offset = float(p('rc_pitch_offset'))
        self.rc_yaw_out = 1500.0
        self.liftoff_time = None
        self.land_with_fc_command = bool(p('land_with_fc_command'))
        self.land_cmd_sent = False
        self.auto_takeoff = bool(p('auto_takeoff'))
        self.takeoff_ref_z = float(p('takeoff_ref_z'))
        self.ff_timeout = float(p('ff_timeout'))
        self.use_ff_accel = bool(p('use_ff_accel'))
        self.ref_vel = (0.0, 0.0, 0.0)
        self.ref_acc = (0.0, 0.0, 0.0)
        self.ref_time = None
        self.takeoff_requested = False
        self.need_ref_gap = False
        self._last_ref_rx = None
        self._logged_sp = None

        self.mode = WAIT_LOCK
        self.mode_start = None
        self.setpoint_z = 0.0

        self.last_state_estimate_time = None
        self.vision_ok = False
        self.vision_ok_since = None
        self.vision_lost_since = None

        self.curr_x = self.target_x
        self.curr_y = self.target_y
        self.curr_z = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.vz = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        self.tof_z = None
        self.tof_vz = 0.0
        self.tof_time = None

        self.kp_xy, self.ki_xy, self.kd_xy = (float(p(k)) for k in ('kp_xy', 'ki_xy', 'kd_xy'))
        self.kp_z, self.ki_z, self.kd_z = (float(p(k)) for k in ('kp_z', 'ki_z', 'kd_z'))
        self.kp_yaw = float(p('kp_yaw'))
        self.int_lim_xy = float(p('int_limit_xy'))
        self.int_lim_z = float(p('int_limit_z'))
        self.int_x = 0.0
        self.int_y = 0.0
        self.int_z = 0.0


        self.create_subscription(
            Odometry, f'/{self.drone_ns}/state_estimate', self.state_estimate_cb, 10)
        self.create_subscription(
            Bool, f'/{self.drone_ns}/state_estimate/vision_ok', self.vision_cb, 10)
        self.create_subscription(
            LaserScan, f'/{self.drone_ns}/tof', self.tof_cb, qos_profile_sensor_data)
        self.create_subscription(
            PoseStamped, f'/{self.drone_ns}/setpoint', self.setpoint_cb, 10)
        self.create_subscription(
            MultiDOFJointTrajectoryPoint, f'/{self.drone_ns}/trajectory_ref',
            self.trajectory_ref_cb, 10)
        self.create_subscription(Empty, f'/{self.drone_ns}/land', self.land_cb, 10)
        self.rc_pub = self.create_publisher(
            Int16MultiArray, f'/{self.drone_ns}/rc_command', 10)
        self.debug_pub = self.create_publisher(
            Float64MultiArray, f'/{self.drone_ns}/outer_loop_debug', 10)
        self._last_loop = None
        self.mode_pub = self.create_publisher(
            String, f'/{self.drone_ns}/flight_mode', 10)

        self.dt = 0.02
        self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(
            f'[{self.drone_ns}] Stabilizer Ready -> Target=({self.target_x:.2f}, '
            f'{self.target_y:.2f}, {self.target_z:.2f})m'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def state_estimate_cb(self, msg: Odometry):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        self.curr_z = msg.pose.pose.position.z
        self.vx = msg.twist.twist.linear.x
        self.vy = msg.twist.twist.linear.y
        self.vz = msg.twist.twist.linear.z
        q = msg.pose.pose.orientation
        self.roll, self.pitch, self.yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        self.last_state_estimate_time = self.now()

    def setpoint_cb(self, msg: PoseStamped):
        p = msg.pose.position
        q = msg.pose.orientation
        self._set_target(p.x, p.y, p.z)
        if (q.w != 0.0 or q.z != 0.0) and not self.hold_takeoff_yaw:
            self.target_yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)[2]

    def _set_target(self, x, y, z):
        now = self.now()
        if self.need_ref_gap and (self._last_ref_rx is None or now - self._last_ref_rx >= 1.0):
            self.need_ref_gap = False
        self._last_ref_rx = now
        if z >= self.takeoff_ref_z and not self.need_ref_gap:
            self.takeoff_requested = True
        self.target_x, self.target_y, self.target_z = x, y, max(0.2, z)
        last = self._logged_sp
        if last is None or math.dist(last, (x, y, self.target_z)) > 0.05:
            self._logged_sp = (x, y, self.target_z)
            self.get_logger().info(
                f'[{self.drone_ns}] new setpoint ({x:.2f}, {y:.2f}, {self.target_z:.2f})')

    def trajectory_ref_cb(self, msg: MultiDOFJointTrajectoryPoint):
        if not msg.transforms:
            return
        t = msg.transforms[0].translation
        self._set_target(t.x, t.y, t.z)
        v = msg.velocities[0].linear if msg.velocities else None
        a = msg.accelerations[0].linear if msg.accelerations else None
        self.ref_vel = (v.x, v.y, v.z) if v is not None else (0.0, 0.0, 0.0)
        self.ref_acc = (a.x, a.y, a.z) if a is not None else (0.0, 0.0, 0.0)
        self.ref_time = self.now()

    def ff_fresh(self):
        return self.ref_time is not None and self.now() - self.ref_time <= self.ff_timeout

    def land_cb(self, _msg):
        if self.mode in (TAKEOFF, HOLD):
            self.set_mode(LAND, '(commanded)')

    def vision_cb(self, msg: Bool):
        now = self.now()
        if msg.data and not self.vision_ok:
            self.vision_ok_since = now
        if not msg.data and self.vision_ok:
            self.vision_lost_since = now
        if not msg.data and self.vision_lost_since is None:
            self.vision_lost_since = now
        self.vision_ok = msg.data

    def tof_cb(self, msg: LaserScan):
        if not msg.ranges:
            return
        r = float(msg.ranges[0])
        now = self.now()
        if math.isfinite(r) and r >= msg.range_min:
            z = r * math.cos(self.roll) * math.cos(self.pitch) + 0.012
        elif math.isfinite(r) or r < 0.0:
            z = 0.0
        else:
            return
        if self.tof_z is not None and self.tof_time is not None and now - self.tof_time > 1e-4:
            raw_vz = (z - self.tof_z) / (now - self.tof_time)
            self.tof_vz = 0.7 * self.tof_vz + 0.3 * raw_vz
        self.tof_z = z
        self.tof_time = now

    def set_mode(self, mode, reason=''):
        if mode == self.mode:
            return
        self.get_logger().warn(f'[{self.drone_ns}] {self.mode} -> {mode} {reason}')
        self.mode = mode
        self.mode_start = self.now()
        if mode in (TAKEOFF, LAND):
            self.int_x = self.int_y = 0.0
        if mode == LAND:
            self.land_cmd_sent = False
            self.takeoff_requested = False
            self.need_ref_gap = True
            self.ref_time = None
        if mode == TAKEOFF:
            self.int_z = 0.0
            self.setpoint_z = max(self.curr_z, 0.0)
            self.rc_yaw_out = 1500.0
            self.liftoff_time = None
            if self.hold_takeoff_yaw:
                self.target_yaw = self.yaw
                self.get_logger().info(
                    f'[{self.drone_ns}] holding take-off heading {math.degrees(self.yaw):+.1f} deg')
        self.on_mode_change(mode)

    def on_mode_change(self, mode):
        pass

    def axis_u(self, axis, e, q, d):
        if axis == 'z':
            return self.kp_z * e + self.ki_z * q + self.kd_z * d
        return self.kp_xy * e + self.ki_xy * q + self.kd_xy * d

    def yaw_stick(self, limit):
        err = math.atan2(math.sin(self.target_yaw - self.yaw), math.cos(self.target_yaw - self.yaw))
        if abs(err) <= self.yaw_deadband:
            err = 0.0
        else:
            err -= math.copysign(self.yaw_deadband, err)
        want = clamp(1500.0 - self.kp_yaw * err, 1500 - limit, 1500 + limit)
        if self.yaw_slew > 0.0:
            step = self.yaw_slew * self.dt
            want = clamp(want, self.rc_yaw_out - step, self.rc_yaw_out + step)
        self.rc_yaw_out = want
        return want

    def publish_rc(self, roll, pitch, yaw, throttle, aux4, cmd=0):
        msg = Int16MultiArray()
        msg.data = [int(roll), int(pitch), int(yaw), int(throttle), int(aux4), int(cmd)]
        self.rc_pub.publish(msg)

    def estimate_fresh(self, now):
        return (self.last_state_estimate_time is not None
                and now - self.last_state_estimate_time <= self.state_estimate_timeout)

    def vision_lost(self, now):
        return (not self.vision_ok and self.vision_lost_since is not None
                and now - self.vision_lost_since > self.vision_loss_timeout)

    def control_loop(self):
        now = self.now()
        if self.mode_start is None:
            self.mode_start = now
        self.mode_pub.publish(String(data=self.mode))

        if self.mode in (WAIT_LOCK, LANDED):
            self.publish_rc(1500, 1500, 1500, 1000, 1000)
            locked = (self.estimate_fresh(now) and self.vision_ok
                      and self.vision_ok_since is not None
                      and now - self.vision_ok_since >= self.lock_settle_time)
            go = self.auto_takeoff or self.takeoff_requested
            again = self.auto_resume or (not self.auto_takeoff and self.takeoff_requested)
            if locked and go and (self.mode == WAIT_LOCK or again):
                self.set_mode(TAKEOFF, '(WhyCon lock acquired)' if self.auto_takeoff
                              else '(take-off requested by planner)')
            return

        if self.mode == TAKEOFF and now - self.mode_start < self.arm_hold_time:
            self.publish_rc(1500, 1500, 1500, 1000, 1500)
            return

        if self.mode in (TAKEOFF, HOLD):
            if not self.estimate_fresh(now):
                self.set_mode(LAND, '(state estimate stale)')
            elif self.vision_lost(now):
                self.set_mode(LAND, '(WhyCon lost / drone out of frame)')

        if self.mode == LAND:
            self.landing_step(now)
            return

        if self.mode == TAKEOFF and self.ff_fresh():
            self.setpoint_z = self.target_z
            if self.curr_z > 0.15 and now - self.mode_start >= self.arm_hold_time + 1.0:
                self.set_mode(HOLD, '(airborne, following trajectory)')
        elif self.mode == TAKEOFF:
            self.setpoint_z = min(self.target_z, self.setpoint_z + self.takeoff_speed * self.dt)
            if self.setpoint_z >= self.target_z and abs(self.curr_z - self.target_z) < 0.1:
                self.set_mode(HOLD, '(reached hover height)')
        else:
            self.setpoint_z = self.target_z

        self.position_step()

    def position_step(self):
        dt = self.dt
        err_x_w = self.target_x - self.curr_x
        err_y_w = self.target_y - self.curr_y
        err_z = self.setpoint_z - self.curr_z

        cos_y = math.cos(self.yaw)
        sin_y = math.sin(self.yaw)
        err_x_body = cos_y * err_x_w + sin_y * err_y_w
        err_y_body = -sin_y * err_x_w + cos_y * err_y_w
        ff = self.ff_fresh()
        rvx, rvy, rvz = self.ref_vel if ff else (0.0, 0.0, 0.0)
        rax, ray, _ = self.ref_acc if (ff and self.use_ff_accel) else (0.0, 0.0, 0.0)
        evx_w, evy_w = self.vx - rvx, self.vy - rvy
        vx_body = cos_y * evx_w + sin_y * evy_w
        vy_body = -sin_y * evx_w + cos_y * evy_w
        ax_body = cos_y * rax + sin_y * ray
        ay_body = -sin_y * rax + cos_y * ray
        g = 9.81
        ff_pitch = math.degrees(math.atan2(ax_body, g)) / self.angle_scale
        ff_roll = -math.degrees(math.atan2(ay_body, g)) / self.angle_scale

        if self.curr_z > 0.15 and self.vision_ok:
            li, lz = self.int_lim_xy, self.int_lim_z
            self.int_x = clamp(self.int_x + err_x_body * dt, -li, li)
            self.int_y = clamp(self.int_y + err_y_body * dt, -li, li)
            self.int_z = clamp(self.int_z + err_z * dt, -lz, lz)

        lim = self.max_tilt_rc
        u_pitch = clamp(self.axis_u('x', err_x_body, self.int_x, -vx_body) + ff_pitch, -lim, lim)
        u_roll = clamp(-self.axis_u('y', err_y_body, self.int_y, -vy_body) + ff_roll, -lim, lim)
        if not self.vision_ok:
            u_pitch = u_roll = 0.0
        now_sim, now_wall = self.now(), time.monotonic()
        if self._last_loop is not None:
            self.debug_pub.publish(Float64MultiArray(data=[
                self.int_x, self.int_y, self.int_z, err_x_body, err_y_body, u_pitch, u_roll,
                now_sim - self._last_loop[0], now_wall - self._last_loop[1], float(ff)]))
        self._last_loop = (now_sim, now_wall)
        if self.liftoff_time is None and self.curr_z > 0.10:
            self.liftoff_time = now_sim
        trim = 0.0 if self.liftoff_time is None else min(1.0, now_sim - self.liftoff_time)
        rc_pitch = mm.angle_deg_to_stick(u_pitch * self.angle_scale) + trim * self.rc_pitch_offset
        rc_roll = mm.angle_deg_to_stick(u_roll * self.angle_scale) + trim * self.rc_roll_offset

        if self.throttle_mode == 'climb_rate':
            vz_cmd = clamp(self.axis_u('z', err_z, self.int_z, -(self.vz - rvz)) + rvz,
                           -self.max_descent, self.max_climb)
            rc_throttle = mm.climb_cms_to_throttle(vz_cmd * 100.0)
        else:
            rc_throttle = self.hover_throttle + self.axis_u('z', err_z, self.int_z, -self.vz)

        rc_yaw = self.yaw_stick(self.max_yaw_rc) if self.curr_z > 0.1 else 1500.0

        self.publish_rc(
            rc_roll,
            rc_pitch,
            rc_yaw,
            clamp(rc_throttle, self.throttle_min, self.throttle_max),
            1500,
        )

    def landing_step(self, now):
        tof_fresh = self.tof_time is not None and now - self.tof_time < 0.3
        elapsed = now - self.mode_start

        if self.land_with_fc_command:
            cmd = 0 if self.land_cmd_sent else 2
            self.land_cmd_sent = True
            touched_down = tof_fresh and self.tof_z <= self.land_disarm_height
            if touched_down or elapsed > self.land_timeout:
                self.set_mode(LANDED, '(touchdown)' if touched_down else '(landing timeout)')
                self.publish_rc(1500, 1500, 1500, 1000, 1000)
                return
            self.publish_rc(1500, 1500, 1500, 1500, 1500, cmd)
            return

        throttle = mm.climb_cms_to_throttle(-self.land_speed * 100.0)
        touched_down = tof_fresh and self.tof_z <= self.land_disarm_height

        if touched_down or elapsed > self.land_timeout:
            self.set_mode(LANDED, '(touchdown)' if touched_down else '(landing timeout)')
            self.publish_rc(1500, 1500, 1500, 1000, 1000)
            return

        rc_yaw = 1500
        if self.estimate_fresh(now):
            rc_yaw = self.yaw_stick(min(self.max_yaw_rc, 150.0))
        self.publish_rc(1500, 1500, rc_yaw, throttle, 1500)


def main(args=None):
    rclpy.init(args=args)
    node = PlutoOuterLoopPID()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_rc(1500, 1500, 1500, 1000, 1000)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
