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

from drona_controller.tools.events import EventPub

from drona_controller.firmware import magis_model as mm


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
            'liftoff_height': 0.06,
            'liftoff_confirm_s': 0.2,
            'takeoff_abort_s': 0.0,
            'takeoff_abort_slide': 0.0,
            'runaway_vz': 0.0,
            'runaway_vz_s': 0.4,
            'runaway_vz_hard': 0.0,
            'runaway_above': 0.0,
            'takeoff_speed': 0.4,
            'arm_time': 1.0,
            'takeoff_max_lead': 0.10,
            'max_height': 0.0,
            'kill_height': 0.0,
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
            'land_guided': False,
            'land_slow_height': 0.30,
            'land_slow_speed': 0.08,
            'land_touch_height': 0.10,
            'land_touch_vz': 0.03,
            'land_vz_avg_s': 0.3,
            'land_touch_s': 0.3,
            'land_skid_speed': 0.08,
            'land_skid_s': 0.2,
            'land_touch_max_s': 0.5,
            'land_glitch_below': 0.15,
            'land_floor_wait': 3.0,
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
        self.liftoff_height = float(p('liftoff_height'))
        self.liftoff_confirm_s = float(p('liftoff_confirm_s'))
        self.takeoff_abort_s = float(p('takeoff_abort_s'))
        self.takeoff_abort_slide = float(p('takeoff_abort_slide'))
        self.runaway_vz = float(p('runaway_vz'))
        self.runaway_vz_s = float(p('runaway_vz_s'))
        self.runaway_vz_hard = float(p('runaway_vz_hard'))
        self.runaway_above = float(p('runaway_above'))
        self.ground_z, self.ground_xy = 0.0, (0.0, 0.0)
        self.lifted = True
        self._above_for = 0.0
        self.climb_start = None
        self._runaway_n = 0
        self._fast_for = 0.0
        self.takeoff_speed = float(p('takeoff_speed'))
        self.arm_time = float(p('arm_time'))
        self.takeoff_max_lead = float(p('takeoff_max_lead'))
        self.max_height = float(p('max_height'))
        self.kill_height = float(p('kill_height'))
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
        self.land_guided = bool(p('land_guided'))
        self.land_slow_height = float(p('land_slow_height'))
        self.land_slow_speed = float(p('land_slow_speed'))
        self.land_touch_height = float(p('land_touch_height'))
        self.land_touch_vz = float(p('land_touch_vz'))
        self.land_touch_s = float(p('land_touch_s'))
        self.land_floor_wait = float(p('land_floor_wait'))
        self.land_skid_speed = float(p('land_skid_speed'))
        self.land_skid_s = float(p('land_skid_s'))
        self.land_touch_max_s = float(p('land_touch_max_s'))
        self._land_since_touch = None
        self.land_glitch_below = float(p('land_glitch_below'))
        self.land_vz_avg_s = float(p('land_vz_avg_s'))
        self._land_skid_for, self._land_ref_low, self._land_vzf = 0.0, False, 0.0
        self._land_touched = False
        self._land_fallback, self._land_fallback_t = True, None
        self._land_xy, self._land_touch_for, self._land_stuck_for = (0.0, 0.0), 0.0, 0.0
        self._land_at_floor = False
        self.land_vz_ff = 0.0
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
        self.events = EventPub(self, f'/{self.drone_ns}/events')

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

    def _set_target(self, x, y, z, min_up=0.2):
        now = self.now()
        if self.need_ref_gap and (self._last_ref_rx is None or now - self._last_ref_rx >= 1.0):
            self.need_ref_gap = False
        self._last_ref_rx = now
        if z >= self.takeoff_ref_z and not self.need_ref_gap:
            self.takeoff_requested = True
        self.target_x, self.target_y, self.target_z = x, y, max(self.ground_z + min_up, z)
        last = self._logged_sp
        if last is None or math.dist(last, (x, y, self.target_z)) > 0.05:
            self._logged_sp = (x, y, self.target_z)
            self.get_logger().info(
                f'[{self.drone_ns}] new setpoint ({x:.2f}, {y:.2f}, {self.target_z:.2f})')

    def trajectory_ref_cb(self, msg: MultiDOFJointTrajectoryPoint):
        if not msg.transforms:
            return
        t = msg.transforms[0].translation
        self._set_target(t.x, t.y, t.z, min_up=0.0)
        v = msg.velocities[0].linear if msg.velocities else None
        a = msg.accelerations[0].linear if msg.accelerations else None
        self.ref_vel = (v.x, v.y, v.z) if v is not None else (0.0, 0.0, 0.0)
        self.ref_acc = (a.x, a.y, a.z) if a is not None else (0.0, 0.0, 0.0)
        self.ref_time = self.now()

    def ff_fresh(self):
        if self.mode == LAND:
            return False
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
        self.events('mode', f'{self.mode} -> {mode} {reason}'.strip())
        self.mode = mode
        self.mode_start = self.now()
        if mode in (TAKEOFF, LAND):
            self.int_x = self.int_y = 0.0
        if mode == LAND:
            self.land_cmd_sent = False
            self._land_fallback, self._land_fallback_t = not self.land_guided, self.mode_start
            near = math.hypot(self.target_x - self.curr_x, self.target_y - self.curr_y) < 0.3
            self._land_xy = (self.target_x, self.target_y) if near else (self.curr_x, self.curr_y)
            self._land_touch_for, self._land_stuck_for, self.land_vz_ff = 0.0, 0.0, 0.0
            self._land_at_floor = self._land_ref_low = False
            self._land_skid_for, self._land_vzf = 0.0, self.vz
            self._land_touched, self._land_since_touch = False, None
            self.setpoint_z = self.curr_z
            self.takeoff_requested = False
            self.need_ref_gap = True
            self.ref_time = None
        if mode == TAKEOFF:
            self.int_z = 0.0
            self.setpoint_z = max(self.curr_z, 0.0)
            self.ground_z, self.ground_xy = self.curr_z, (self.curr_x, self.curr_y)
            self.lifted, self._above_for, self.climb_start = False, 0.0, None
            self.rc_yaw_out = 1500.0
            self.liftoff_time = None
            if self.hold_takeoff_yaw:
                self.target_yaw = self.yaw
                self.get_logger().info(f'[{self.drone_ns}] holding take-off heading '
                                       f'{math.degrees(self.yaw):+.1f} deg')
        if mode in (TAKEOFF, HOLD):
            self._runaway_n, self._fast_for = 0, 0.0
        self.on_mode_change(mode)

    def height_up(self):
        return self.curr_z - self.ground_z

    def on_mode_change(self, mode):
        pass

    trim_ramp_s = 1.0

    def trim_start(self):
        return self.height_up() > 0.10

    def trim_offsets(self, now):
        if self.liftoff_time is None and self.trim_start():
            self.liftoff_time = now
        if self.mode == LAND and self._land_touched:
            return 0.0, 0.0
        f = 0.0 if self.liftoff_time is None else min(1.0, (now - self.liftoff_time) / max(self.trim_ramp_s, 1e-3))
        return f * self.rc_roll_offset, f * self.rc_pitch_offset

    def yaw_stick(self, limit):
        d = self.target_yaw - self.yaw
        err = math.atan2(math.sin(d), math.cos(d))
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

    def axis_u(self, axis, e, q, d):
        if axis == 'z':
            return self.kp_z * e + self.ki_z * q + self.kd_z * d
        return self.kp_xy * e + self.ki_xy * q + self.kd_xy * d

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

    def update_liftoff(self):
        if self.lifted or self.mode != TAKEOFF:
            return
        rise = self.curr_z - self.ground_z
        if rise >= 2.0 * self.liftoff_height:
            self.lifted = True
        elif rise >= self.liftoff_height:
            self._above_for += self.dt
            self.lifted = self._above_for >= self.liftoff_confirm_s
        else:
            self._above_for = 0.0
        if self.lifted:
            self.get_logger().info(f'[{self.drone_ns}] lift-off at {rise:.2f} m above the take-off point, '
                                   f'{self.now() - self.climb_start:.2f} s after the climb began')

    def takeoff_abort_reason(self, now):
        if self.lifted:
            return ''
        if self.takeoff_abort_s > 0.0 and now - self.climb_start > self.takeoff_abort_s:
            return f'not off the floor {self.takeoff_abort_s:.1f} s after the climb began'
        slide = math.hypot(self.curr_x - self.ground_xy[0], self.curr_y - self.ground_xy[1])
        if self.takeoff_abort_slide > 0.0 and self.vision_ok and slide > self.takeoff_abort_slide:
            return f'slid {slide:.2f} m on the floor'
        return ''

    def runaway_reason(self):
        if not self.vision_ok:
            return ''
        ref = max(self.target_z, self.setpoint_z)
        if self.runaway_above > 0.0 and self.curr_z > ref + self.runaway_above:
            return f'{self.curr_z:.2f} m, {self.curr_z - ref:.2f} m above the reference'
        fast = self.runaway_vz > 0.0 and self.vz > self.runaway_vz
        self._fast_for = self._fast_for + self.dt if fast else 0.0
        if fast and self._fast_for >= self.runaway_vz_s:
            return f'climbing above {self.runaway_vz:.1f} m/s for {self._fast_for:.1f} s ({self.vz:.2f} m/s)'
        hard = self.runaway_vz_hard > 0.0 and self.vz > self.runaway_vz_hard
        self._runaway_n = self._runaway_n + 1 if hard else 0
        if self._runaway_n >= 3:
            return f'climbing at {self.vz:.2f} m/s'
        return ''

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

        if self.mode == TAKEOFF and now - self.mode_start < self.arm_time:
            self.publish_rc(1500, 1500, 1500, 1000, 1500)
            return

        if self.mode == TAKEOFF:
            if self.climb_start is None:
                self.climb_start = now
            self.update_liftoff()
            reason = self.takeoff_abort_reason(now)
            if reason:
                self.get_logger().error(f'[{self.drone_ns}] take-off aborted: {reason}; disarming on the floor')
                self.events('takeoff_abort', reason)
                self.takeoff_requested = False
                self.need_ref_gap = True
                self.set_mode(LANDED, f'(take-off aborted: {reason})')
                self.publish_rc(1500, 1500, 1500, 1000, 1000)
                return

        if self.mode in (TAKEOFF, HOLD):
            runaway = self.runaway_reason()
            if runaway:
                self.set_mode(LAND, f'(run-away climb: {runaway})')
            elif not self.estimate_fresh(now):
                self.set_mode(LAND, '(state estimate stale)')
            elif self.vision_lost(now):
                self.set_mode(LAND, '(WhyCon lost / drone out of frame)')
            elif self.max_height > 0.0 and self.curr_z > self.max_height:
                self.set_mode(LAND, f'(height {self.curr_z:.2f} m above max_height {self.max_height:.2f} m)')
        over_kill = (self.kill_height > 0.0 and self.mode in (TAKEOFF, HOLD, LAND)
                     and self.curr_z > self.kill_height)
        camera_fix = self.vision_ok and self.estimate_fresh(now)
        if over_kill and not camera_fix:
            self.get_logger().warn(f'[{self.drone_ns}] estimate {self.curr_z:.2f} m above kill_height without a '
                                   'camera fix: not cutting the motors, landing', throttle_duration_sec=1.0)
            if self.mode != LAND:
                self.set_mode(LAND, '(above kill_height without a camera fix)')
        if over_kill and camera_fix:
            self.get_logger().error(f'[{self.drone_ns}] height {self.curr_z:.2f} m above kill_height '
                                    f'{self.kill_height:.2f} m: CUTTING MOTORS')
            self.events('kill_height', f'{self.curr_z:.2f} m > {self.kill_height:.2f} m: motors cut')
            self.takeoff_requested = False
            self.need_ref_gap = True
            self.set_mode(LANDED, '(kill_height)')
            self.publish_rc(1500, 1500, 1500, 1000, 1000)
            return

        if self.mode == LAND:
            self.landing_step(now)
            return

        if self.mode == TAKEOFF and self.ff_fresh():
            self.setpoint_z = self.target_z
            if self.height_up() > 0.15:
                self.set_mode(HOLD, '(airborne, following trajectory)')
        elif self.mode == TAKEOFF:
            self.setpoint_z = min(self.target_z, self.setpoint_z + self.takeoff_speed * self.dt)
            if self.setpoint_z >= self.target_z and abs(self.curr_z - self.target_z) < 0.1:
                self.set_mode(HOLD, '(reached hover height)')
        else:
            self.setpoint_z = self.target_z
        if self.mode == TAKEOFF:
            self.setpoint_z = min(self.setpoint_z, self.curr_z + self.takeoff_max_lead)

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

        if self.height_up() > 0.15 and self.vision_ok:
            li, lz = self.int_lim_xy, self.int_lim_z
            self.int_x = clamp(self.int_x + err_x_body * dt, -li, li)
            self.int_y = clamp(self.int_y + err_y_body * dt, -li, li)
            self.int_z = clamp(self.int_z + err_z * dt, -lz, lz)

        lim = self.max_tilt_rc
        u_pitch = clamp(self.axis_u('x', err_x_body, self.int_x, -vx_body) + ff_pitch, -lim, lim)
        u_roll = clamp(-self.axis_u('y', err_y_body, self.int_y, -vy_body) + ff_roll, -lim, lim)
        now_sim, now_wall = self.now(), time.monotonic()
        if self._last_loop is not None:
            self.debug_pub.publish(Float64MultiArray(data=[
                self.int_x, self.int_y, self.int_z, err_x_body, err_y_body, u_pitch, u_roll,
                now_sim - self._last_loop[0], now_wall - self._last_loop[1], float(ff)]))
        self._last_loop = (now_sim, now_wall)
        trim_roll, trim_pitch = self.trim_offsets(now_sim)
        rc_pitch = mm.angle_deg_to_stick(u_pitch * self.angle_scale) + trim_pitch
        rc_roll = mm.angle_deg_to_stick(u_roll * self.angle_scale) + trim_roll

        if self.throttle_mode == 'climb_rate':
            vz_cmd = clamp(self.axis_u('z', err_z, self.int_z, -(self.vz - rvz)) + rvz,
                           -self.max_descent, self.max_climb)
            rc_throttle = mm.climb_cms_to_throttle(vz_cmd * 100.0)
        else:
            rc_throttle = self.hover_throttle + self.axis_u('z', err_z, self.int_z, -self.vz)

        rc_yaw = self.yaw_stick(self.max_yaw_rc) if self.height_up() > 0.1 else 1500.0

        self.publish_rc(
            rc_roll,
            rc_pitch,
            rc_yaw,
            clamp(rc_throttle, self.throttle_min, self.throttle_max),
            1500,
        )

    def disarm_landed(self, reason):
        self.set_mode(LANDED, reason)
        self.publish_rc(1500, 1500, 1500, 1000, 1000)

    def _in_touch_band(self):
        g = self.ground_z
        return g - self.land_glitch_below <= self.curr_z <= g + self.land_touch_height

    def guided_landing_step(self, now):
        if not (self.vision_ok and self.estimate_fresh(now)):
            if self._land_ref_low and self._in_touch_band():
                self.disarm_landed('(touchdown, camera lost on the floor)')
                return True
            return self._land_fall_back(now, 'no camera fix')
        g = self.ground_z
        speed = self.land_slow_speed if self.curr_z < g + self.land_slow_height else self.land_speed
        floor_sp = g - 0.05
        self.setpoint_z = max(g - 0.5, self.setpoint_z - speed * self.dt)
        at_floor = self._land_at_floor = self.setpoint_z <= floor_sp
        ref_low = self._land_ref_low = self.setpoint_z <= g + self.land_touch_height
        self.land_vz_ff = -speed

        a = self.dt / (self.land_vz_avg_s + self.dt)
        self._land_vzf += a * (self.vz - self._land_vzf)
        band = ref_low and self._in_touch_band()
        self._land_touched = self._land_touched or band
        settled = band and self._land_vzf > -0.5 * self.land_slow_speed
        self._land_since_touch = (self._land_since_touch or 0.0) + self.dt if settled else None
        still = band and abs(self._land_vzf) < self.land_touch_vz
        sliding = band and math.hypot(self.vx, self.vy) > self.land_skid_speed
        self._land_touch_for = self._land_touch_for + self.dt if still else 0.0
        self._land_skid_for = self._land_skid_for + self.dt if sliding else 0.0
        tof_fresh = self.tof_time is not None and now - self.tof_time < 0.3
        tof_down = (tof_fresh and self.tof_z <= self.land_disarm_height
                    and self.curr_z < g + 0.15)
        if tof_down:
            self.disarm_landed('(touchdown, ToF)')
            return True
        if self._land_touch_for >= self.land_touch_s:
            self.disarm_landed('(touchdown, camera)')
            return True
        if self._land_skid_for >= self.land_skid_s:
            self.disarm_landed('(touchdown, sliding on the floor)')
            return True
        if self._land_since_touch is not None and self._land_since_touch >= self.land_touch_max_s:
            self.disarm_landed(f'(touchdown, settled in the floor band {self._land_since_touch:.1f} s)')
            return True
        stuck = at_floor and self.curr_z > g + self.land_touch_height and abs(self.vz) < self.land_touch_vz
        self._land_stuck_for = self._land_stuck_for + self.dt if stuck else 0.0
        if self._land_stuck_for > self.land_floor_wait:
            return self._land_fall_back(now, f'stopped {self.curr_z - g:.2f} m above the take-off height')
        if now - self.mode_start > self.land_timeout + 10.0:
            return self._land_fall_back(now, f'not down after {now - self.mode_start:.0f} s')
        self.target_x, self.target_y = self._land_xy
        self.position_step()
        return True

    def _land_fall_back(self, now, why):
        self.get_logger().warn(f'[{self.drone_ns}] guided landing: {why}; '
                               + ('firmware auto-land' if self.land_with_fc_command else 'ToF descent'))
        self.events('land_fallback', why)
        self._land_fallback, self._land_fallback_t = True, now
        self.land_vz_ff = 0.0
        return False

    def landing_step(self, now):
        if not self._land_fallback and self.guided_landing_step(now):
            return
        tof_fresh = self.tof_time is not None and now - self.tof_time < 0.3
        elapsed = now - (self._land_fallback_t if self._land_fallback_t is not None else self.mode_start)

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
            err_yaw = math.atan2(math.sin(self.target_yaw - self.yaw),
                                 math.cos(self.target_yaw - self.yaw))
            rc_yaw = clamp(1500.0 - self.kp_yaw * err_yaw, 1350, 1650)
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
