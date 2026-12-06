#!/usr/bin/env python3

import math
import os
import threading
import numpy as np
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
from sensor_msgs.msg import (
    CameraInfo, FluidPressure, Image, Imu, LaserScan, MagneticField)
from whycode_interfaces.msg import MarkerArray

from magis_ros_controller.adaptive_ekf import AdaptiveEKF, EKFConfig, Measurement, SensorSpec


class LinearPositionModel:

    def __init__(self, indices):
        self.indices = tuple(indices)
        self._H = np.zeros((len(self.indices), 9))
        for row, index in enumerate(self.indices):
            self._H[row, index] = 1.0

    def h(self, state):
        return state[np.asarray(self.indices)]

    def H(self, _state):
        return self._H


def _wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _euler_to_quaternion(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


class PlutoStateEstimator(Node):

    def __init__(self):
        super().__init__('pluto_state_estimator')
        self._declare_parameters()
        self._read_parameters()

        self._lock = threading.RLock()
        self._filter = None
        self._depth_msg = None
        self._camera_intrinsics = None
        self._barometer_samples = []
        self._barometer_reference = None

        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._gyro_x = 0.0
        self._gyro_y = 0.0
        self._gyro_z = 0.0
        self._world_mag_angle = None
        self._yaw_variance = self.imu_yaw_std ** 2
        self._attitude_ready = False
        self._last_imu_stamp = None
        self._next_predict_stamp = None
        self._last_mag_stamp = None
        self._fc_yaw0 = None
        self._last_whycon_xy = None
        self._yaw_corr = 0.0
        self._last_fc_att_stamp = None
        self._yaw_ref = None
        self._yaw_ref_src = ''
        self._yaw_id = None
        self._vyaw_init = []
        self._vyaw_innov = []
        self._vision_yaw_ready = False
        self._vision_yaw = None
        self._last_raw_angle = None
        self._vyaw_updates = 0
        self._vyaw_rejects = 0
        self._vyaw_consec_rejects = 0

        self._mag_rejections = 0
        self._mag_updates = 0
        self._updates = dict.fromkeys(('whycon', 'rgbd', 'tof', 'barometer'), 0)
        self._rejects = dict.fromkeys(self._updates, 0)

        self._image_group = MutuallyExclusiveCallbackGroup()
        self._sensor_group = MutuallyExclusiveCallbackGroup()
        self._publish_group = MutuallyExclusiveCallbackGroup()
        qos = qos_profile_sensor_data

        self._odom_pub = self.create_publisher(Odometry, self.output_topic, 10)
        self._bias_pub = self.create_publisher(Vector3Stamped, self.bias_topic, 10)
        self._vision_pub = self.create_publisher(Bool, self.vision_topic, 10)

        self.create_subscription(
            Imu, self.imu_topic, self._on_imu, qos, callback_group=self._sensor_group)
        if self.attitude_source == 'fc':
            self.create_subscription(
                Vector3Stamped, f'/{self.drone_ns}/magis_attitude_deg', self._on_fc_attitude,
                qos, callback_group=self._sensor_group)
        self.create_subscription(
            MagneticField, self.mag_topic, self._on_magnetometer, qos,
            callback_group=self._sensor_group)
        self.create_subscription(
            String, f'/{self.drone_ns}/flight_mode', self._on_flight_mode, 10,
            callback_group=self._sensor_group)
        self.create_subscription(
            LaserScan, self.tof_topic, self._on_tof, qos, callback_group=self._sensor_group)
        self.create_subscription(
            FluidPressure, self.baro_topic, self._on_barometer, qos,
            callback_group=self._sensor_group)
        self.create_subscription(
            MarkerArray, self.whycon_topic, self._on_whycon, qos,
            callback_group=self._sensor_group)
        self.create_subscription(
            Image, self.depth_topic, self._on_depth, qos, callback_group=self._image_group)
        self.create_subscription(
            CameraInfo, self.info_topic, self._on_camera_info, qos,
            callback_group=self._image_group)

        self.create_timer(
            1.0 / self.publish_rate, self._publish_state, callback_group=self._publish_group)
        self.create_timer(
            2.0, self._log_status, callback_group=self._publish_group)

        self.get_logger().info(
            f'Adaptive EKF Ready for [{self.drone_ns}] at init_xy=({self.init_x:.2f}, {self.init_y:.2f}) '
            f'-> publishing {self.output_topic}'
        )

    def _declare_parameters(self):
        defaults = {
            'drone_ns': 'pluto_1',
            'init_x': 0.0,
            'init_y': 0.0,
            'init_z': 0.05,
            'world_frame': 'map',
            'whycon_topic': '/whycode_node/markers',
            'depth_topic': '/overhead_cam/depth_image',
            'info_topic': '/overhead_cam/camera_info',
            'camera_height': 3.0,
            'camera_x': 0.0,
            'camera_y': 0.0,
            'whycon_frame': 'camera',
            'arena_offset_x': 0.0,
            'arena_offset_y': 0.0,
            'arena_swap_xy': True,
            'arena_sign_x': 1.0,
            'arena_sign_y': -1.0,
            'arena_sign_z': -1.0,
            'marker_z_offset': 0.0258,
            'horizontal_fov': 1.21126,
            'depth_min': 0.28,
            'depth_max': 10.0,
            'use_rgbd': True,
            'use_whycon': True,
            'use_magnetometer': True,
            'attitude_source': 'internal',
            'zero_fc_yaw_at_start': True,
            'use_imu_accel': True,
            'use_tilt_model': False,
            'tilt_max_deg': 25.0,
            'tilt_drag': 0.0,
            'imu_includes_gravity': True,
            'gravity': 9.8,
            'imu_yaw_std': 0.03,
            'mag_yaw_std': 0.20,
            'mag_gate_rad': 1.0,
            'use_whycon_yaw': False,
            'whycon_yaw_sign': -1.0,
            'whycon_angle_ref': float('nan'),
            'yaw_refs_file': '',
            'whycon_yaw_init_frames': 15,
            'whycon_yaw_std': 0.08,
            'whycon_yaw_median': 3,
            'whycon_yaw_gate_rad': 0.35,
            'whycon_yaw_reset_after': 15,
            'whycon_yaw_reconverge_gain': 0.03,
            'fc_yaw_drift_std': 0.05,
            'baro_ref_samples': 50,
            'publish_rate': 25.0,
            'predict_rate': 25.0,
            'sigma_a_xy': 1.2,
            'sigma_a_z': 0.9,
            'sigma_bias': 0.02,
            'initial_position_std': 0.3,
            'initial_velocity_std': 0.5,
            'initial_bias_std': 0.2,
            'whycon_std_xy': 0.02,
            'whycon_std_z': 0.06,
            'rgbd_std_xy': 0.04,
            'rgbd_std_z': 0.04,
            'tof_std': 0.02,
            'barometer_std': 0.60,
            'tof_ground_offset': -0.012,
            'ground_hold': True,
            'history_s': 0.6,
            'reacq_gap': 0.3, 'reacq_speed': 0.8, 'reacq_gap_max': 5.0, 'reacq_vel_std': 0.5,
            'marker_match_radius': 0.45,
            'reacquire_after': 0.5,
            'reacquire_radius': 1.5,
            'vision_timeout': 0.3,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self):
        p = self.get_parameter
        self.drone_ns = p('drone_ns').value.strip('/')
        self.init_x = float(p('init_x').value)
        self.init_y = float(p('init_y').value)
        self.init_z = float(p('init_z').value)
        self.world_frame = p('world_frame').value
        self.body_frame = f'{self.drone_ns}/base_link'

        self.output_topic = f'/{self.drone_ns}/state_estimate'
        self.bias_topic = f'/{self.drone_ns}/state_estimate/accel_bias'
        self.imu_topic = f'/{self.drone_ns}/imu'
        self.mag_topic = f'/{self.drone_ns}/magnetic_field'
        self.tof_topic = f'/{self.drone_ns}/tof'
        self.baro_topic = f'/{self.drone_ns}/air_pressure'

        self.whycon_topic = p('whycon_topic').value
        self.depth_topic = p('depth_topic').value
        self.info_topic = p('info_topic').value
        self.camera_height = float(p('camera_height').value)
        self.camera_x = float(p('camera_x').value)
        self.camera_y = float(p('camera_y').value)
        self.whycon_frame = str(p('whycon_frame').value)
        if self.whycon_frame not in ('camera', 'arena'):
            raise ValueError(
                f"whycon_frame must be 'camera' or 'arena', got {self.whycon_frame!r}")
        self.arena_offset = (float(p('arena_offset_x').value), float(p('arena_offset_y').value))
        self.arena_swap_xy = bool(p('arena_swap_xy').value)
        self.arena_signs = (float(p('arena_sign_x').value), float(p('arena_sign_y').value),
                            float(p('arena_sign_z').value))
        self.marker_z_offset = float(p('marker_z_offset').value)
        self.reacquire_after = float(p('reacquire_after').value)
        self.reacquire_radius = float(p('reacquire_radius').value)
        self.vision_timeout = float(p('vision_timeout').value)
        self.vision_topic = f'/{self.drone_ns}/state_estimate/vision_ok'
        self.horizontal_fov = float(p('horizontal_fov').value)
        self.depth_min = float(p('depth_min').value)
        self.depth_max = float(p('depth_max').value)
        self.use_rgbd = bool(p('use_rgbd').value)
        self.use_whycon = bool(p('use_whycon').value)
        self.use_magnetometer = bool(p('use_magnetometer').value)
        self.attitude_source = p('attitude_source').value
        self.zero_fc_yaw = bool(p('zero_fc_yaw_at_start').value)
        self.use_imu_accel = bool(p('use_imu_accel').value)
        self.use_tilt_model = bool(p('use_tilt_model').value)
        if self.use_imu_accel and self.use_tilt_model:
            raise SystemExit(
                f'state_estimator {self.drone_ns}: use_imu_accel and use_tilt_model are both true; they are '
                'two models of the same acceleration: set one to false')
        self.tilt_max = math.radians(float(p('tilt_max_deg').value))
        self.tilt_drag = float(p('tilt_drag').value)
        if self.attitude_source == 'fc':
            self.use_magnetometer = False
        self.imu_includes_gravity = bool(p('imu_includes_gravity').value)
        self.gravity = float(p('gravity').value)
        self.imu_yaw_std = float(p('imu_yaw_std').value)
        self.mag_yaw_std = float(p('mag_yaw_std').value)
        self.mag_gate_rad = float(p('mag_gate_rad').value)
        self.use_whycon_yaw = bool(p('use_whycon_yaw').value)
        self.whycon_yaw_sign = float(p('whycon_yaw_sign').value)
        self.whycon_angle_ref = float(p('whycon_angle_ref').value)
        self.yaw_refs = self._load_yaw_refs(str(p('yaw_refs_file').value))
        self.whycon_yaw_init_frames = max(1, int(p('whycon_yaw_init_frames').value))
        self.whycon_yaw_median = max(1, int(p('whycon_yaw_median').value))
        self.whycon_yaw_reconverge_gain = float(p('whycon_yaw_reconverge_gain').value)
        self.whycon_yaw_std = float(p('whycon_yaw_std').value)
        self.whycon_yaw_gate = float(p('whycon_yaw_gate_rad').value)
        self.whycon_yaw_reset_after = max(1, int(p('whycon_yaw_reset_after').value))
        self.fc_yaw_drift_std = float(p('fc_yaw_drift_std').value)
        self.baro_ref_samples = max(1, int(p('baro_ref_samples').value))
        self.publish_rate = max(1.0, float(p('publish_rate').value))
        rate = float(p('predict_rate').value)
        self.predict_period = 1.0 / rate if rate > 0.0 else 0.0
        self.tof_ground_offset = float(p('tof_ground_offset').value)
        self.ground_hold = bool(p('ground_hold').value)
        self._flight_mode = None
        self.marker_match_radius = float(p('marker_match_radius').value)

        self._config = EKFConfig(
            sigma_a_xy=float(p('sigma_a_xy').value),
            sigma_a_z=float(p('sigma_a_z').value),
            sigma_bias=float(p('sigma_bias').value),
            p0_pos=float(p('initial_position_std').value),
            p0_vel=float(p('initial_velocity_std').value),
            p0_bias=float(p('initial_bias_std').value),
            history_s=float(p('history_s').value),
            reacq_gap=float(p('reacq_gap').value),
            reacq_speed=float(p('reacq_speed').value),
            reacq_gap_max=float(p('reacq_gap_max').value),
            reacq_vel_std=float(p('reacq_vel_std').value),
        )
        self._sensors = [
            SensorSpec(
                'whycon', 3,
                np.square([float(p('whycon_std_xy').value),
                           float(p('whycon_std_xy').value),
                           float(p('whycon_std_z').value)]),
                reset_idx=(0, 1, 2), drives_q=True,
            ),
            SensorSpec(
                'rgbd', 3,
                np.square([float(p('rgbd_std_xy').value),
                           float(p('rgbd_std_xy').value),
                           float(p('rgbd_std_z').value)]),
                reset_idx=(0, 1, 2),
            ),
            SensorSpec('tof', 1, np.square([float(p('tof_std').value)]), reset_idx=(2,)),
            SensorSpec('barometer', 1, np.square([float(p('barometer_std').value)]), reset_idx=(2,)),
        ]
        self._models = {
            'whycon': LinearPositionModel((0, 1, 2)),
            'rgbd': LinearPositionModel((0, 1, 2)),
            'tof': LinearPositionModel((2,)),
            'barometer': LinearPositionModel((2,)),
        }

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _ensure_filter(self, stamp):
        if self._filter is None:
            x0 = np.zeros(9)
            x0[0], x0[1], x0[2] = self.init_x, self.init_y, self.init_z
            self._filter = AdaptiveEKF(self._sensors, self._config, x0, stamp)

    def _apply_measurement(self, name, stamp, values):
        self._ensure_filter(stamp)
        result = self._filter.update(
            Measurement(name, stamp, np.asarray(values, dtype=float), self._models[name])
        )
        if result.accepted:
            self._updates[name] += 1
        else:
            self._rejects[name] += 1

    def _on_imu(self, msg):
        stamp = self._stamp(msg)
        with self._lock:
            self._ensure_filter(stamp)
            dt = 0.004 if self._last_imu_stamp is None else (stamp - self._last_imu_stamp)
            self._last_imu_stamp = stamp
            if dt <= 0.0 or dt > 0.1:
                dt = 0.004

            ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z
            if self.attitude_source == 'fc':
                if not self._attitude_ready:
                    return
                self._predict(stamp, ax, ay, az)
                return

            gx, gy, gz = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z
            ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z

            self._gyro_x = 0.7 * gx + 0.3 * self._gyro_x
            self._gyro_y = 0.7 * gy + 0.3 * self._gyro_y
            self._gyro_z = 0.7 * gz + 0.3 * self._gyro_z

            sin_r, cos_r = math.sin(self._roll), math.cos(self._roll)
            cos_p, tan_p = math.cos(self._pitch), math.tan(self._pitch)

            roll_rate = self._gyro_x + (sin_r * tan_p) * self._gyro_y + (cos_r * tan_p) * self._gyro_z
            pitch_rate = cos_r * self._gyro_y - sin_r * self._gyro_z
            yaw_rate = (sin_r / max(abs(cos_p), 1e-3)) * self._gyro_y + (cos_r / max(abs(cos_p), 1e-3)) * self._gyro_z

            roll_gyro = self._roll + roll_rate * dt
            pitch_gyro = self._pitch + pitch_rate * dt
            self._yaw = _wrap_angle(self._yaw + yaw_rate * dt)
            self._yaw_variance += (self.imu_yaw_std * dt) ** 2

            acc_mag = math.sqrt(ax * ax + ay * ay + az * az)
            if 8.8 < acc_mag < 10.8:
                accel_roll = math.atan2(ay, az)
                accel_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
                self._roll = 0.995 * roll_gyro + 0.005 * accel_roll
                self._pitch = 0.995 * pitch_gyro + 0.005 * accel_pitch
            else:
                self._roll = roll_gyro
                self._pitch = pitch_gyro

            self._attitude_ready = True
            self._predict(stamp, ax, ay, az)

    def _on_fc_attitude(self, msg):
        with self._lock:
            yaw = math.radians(msg.vector.z)
            if self._fc_yaw0 is None:
                self._fc_yaw0 = yaw if self.zero_fc_yaw else 0.0
            self._roll = math.radians(msg.vector.x)
            self._pitch = math.radians(msg.vector.y)
            self._yaw = _wrap_angle(yaw - self._fc_yaw0 + self._yaw_corr)
            stamp = self._stamp(msg)
            if self._last_fc_att_stamp is not None:
                dt = min(max(stamp - self._last_fc_att_stamp, 0.0), 0.5)
                self._yaw_variance += self.fc_yaw_drift_std ** 2 * dt
            self._last_fc_att_stamp = stamp
            self._attitude_ready = True

    def _predict(self, stamp, ax, ay, az):
        if self.predict_period > 0.0:
            due = self._next_predict_stamp
            if due is not None and stamp < due - 0.25 * self.predict_period:
                return
            if due is None or stamp - due > self.predict_period:
                due = stamp
            self._next_predict_stamp = due + self.predict_period
        if self.use_imu_accel:
            world_accel = self._body_to_world(np.array([ax, ay, az], dtype=float))
            if self.imu_includes_gravity:
                world_accel[2] -= self.gravity
        elif self.use_tilt_model:
            world_accel = self._tilt_accel()
        else:
            world_accel = np.zeros(3)
        grounded = self._grounded()
        if grounded:
            world_accel = np.zeros(3)
        self._filter.advance(stamp, world_accel)
        if grounded:
            self._filter.x[3:6] = 0.0

        if self.use_whycon and self._last_whycon_xy is None:
            self._filter.x[0:2] = (self.init_x, self.init_y)
            self._filter.x[3:5] = 0.0

        last = self._filter.last_accept_t['whycon']
        if (self._last_whycon_xy is not None and last is not None
                and stamp - last > self.reacquire_after):
            self._filter.x[0:2] = self._last_whycon_xy
            self._filter.x[3:5] = 0.0

    def _whycon_to_world(self, p):
        if self.whycon_frame == 'arena':
            ax = p.x + self.arena_offset[0]
            ay = p.y + self.arena_offset[1]
            if self.arena_swap_xy:
                ax, ay = ay, ax
            sx, sy, sz = self.arena_signs
            return sx * ax, sy * ay, sz * p.z
        return self.camera_x + p.z, self.camera_y + p.y, self.camera_height - p.x

    def _marker_offset_world(self):
        return self._body_to_world(np.array([0.0, 0.0, self.marker_z_offset]))

    def _tilt_accel(self):
        roll, pitch = self._roll, self._pitch
        lim = self.tilt_max
        self._roll = max(-lim, min(lim, roll))
        self._pitch = max(-lim, min(lim, pitch))
        try:
            b = self._body_to_world(np.array([0.0, 0.0, 1.0]))
        finally:
            self._roll, self._pitch = roll, pitch
        accel = np.array([self.gravity * b[0] / b[2], self.gravity * b[1] / b[2], 0.0])
        if self.tilt_drag > 0.0 and self._filter is not None:
            accel[0:2] -= self.tilt_drag * self._filter.x[3:5]
        return accel

    def _body_to_world(self, vector):
        cr, sr = math.cos(self._roll), math.sin(self._roll)
        cp, sp = math.cos(self._pitch), math.sin(self._pitch)
        cy, sy = math.cos(self._yaw), math.sin(self._yaw)
        rotation = np.array([
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ])
        return rotation @ vector

    def _on_magnetometer(self, msg):
        if not self.use_magnetometer or not self._attitude_ready:
            return
        stamp = self._stamp(msg)
        with self._lock:
            if self._last_mag_stamp is not None and stamp <= self._last_mag_stamp:
                return
            self._last_mag_stamp = stamp
            m = msg.magnetic_field
            mx, my, mz = m.x, m.y, m.z
            if mx == 0.0 and my == 0.0 and mz == 0.0:
                return
            cr, sr = math.cos(self._roll), math.sin(self._roll)
            cp, sp = math.cos(self._pitch), math.sin(self._pitch)
            level_x = cp * mx + sp * sr * my + sp * cr * mz
            level_y = cr * my - sr * mz
            if math.hypot(level_x, level_y) < 1e-9:
                return

            if self._world_mag_angle is None:
                self._world_mag_angle = math.atan2(level_y, level_x)

            mag_yaw = _wrap_angle(self._world_mag_angle - math.atan2(level_y, level_x))
            innovation = _wrap_angle(mag_yaw - self._yaw)
            if abs(innovation) > self.mag_gate_rad:
                self._mag_rejections += 1
                return
            var_m = self.mag_yaw_std ** 2
            gain = self._yaw_variance / (self._yaw_variance + var_m)
            self._yaw = _wrap_angle(self._yaw + gain * innovation)
            self._yaw_variance = max(1e-8, (1.0 - gain) * self._yaw_variance)
            self._mag_updates += 1

    def _on_flight_mode(self, msg):
        with self._lock:
            self._flight_mode = msg.data

    def _grounded(self):
        return self.ground_hold and self._flight_mode in ('LANDED', 'WAIT_LOCK')

    def _on_tof(self, msg):
        if not msg.ranges or self._grounded():
            return
        value = float(msg.ranges[0])
        if not math.isfinite(value) or value < msg.range_min or value > msg.range_max:
            return
        stamp = self._stamp(msg)
        with self._lock:
            height = value * math.cos(self._roll) * math.cos(self._pitch) - self.tof_ground_offset
            self._apply_measurement('tof', stamp, [height])

    def _on_barometer(self, msg):
        if self._grounded():
            return
        pressure = float(msg.fluid_pressure)
        if not math.isfinite(pressure) or pressure <= 0.0:
            return
        stamp = self._stamp(msg)
        with self._lock:
            if self._barometer_reference is None:
                self._barometer_samples.append(pressure)
                if len(self._barometer_samples) >= self.baro_ref_samples:
                    self._barometer_reference = float(np.mean(self._barometer_samples))
                return
            height = (self._barometer_reference - pressure) / (1.225 * self.gravity)
            self._apply_measurement('barometer', stamp, [height])

    def _on_camera_info(self, msg):
        with self._lock:
            if self._camera_intrinsics is None and msg.k[0] > 0.0 and msg.k[4] > 0.0:
                self._camera_intrinsics = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def _on_depth(self, msg):
        with self._lock:
            self._depth_msg = msg

    def _on_whycon(self, msg):
        if not self.use_whycon or not msg.markers:
            return
        stamp = self._stamp(msg)
        with self._lock:
            self._ensure_filter(stamp)
            est_pos = self._filter.pos

            best_marker = None
            best_dist = float('inf')
            best_xyz = None

            last = self._filter.last_accept_t['whycon']
            lost = last is None or (stamp - last) > self.reacquire_after
            radius = self.reacquire_radius if lost else self.marker_match_radius
            ref = est_pos
            if lost and self._last_whycon_xy is not None:
                ref = self._last_whycon_xy

            off = self._marker_offset_world()
            for m in msg.markers:
                wx, wy, wz = self._whycon_to_world(m.position.position)
                wx -= off[0]
                wy -= off[1]
                wz -= off[2]
                dist = math.hypot(wx - ref[0], wy - ref[1])
                if dist < best_dist:
                    best_dist = dist
                    best_marker = m
                    best_xyz = [wx, wy, wz]

            if best_marker is None or best_dist > radius:
                return

            self._apply_measurement('whycon', stamp, best_xyz)
            self._last_whycon_xy = (best_xyz[0], best_xyz[1])
            if self.use_whycon_yaw:
                self._fuse_whycon_yaw(best_marker)

            if self.use_rgbd and self._depth_msg is not None:
                self._fuse_depth_at_pixel(stamp, best_marker.u, best_marker.v)

    def _fuse_whycon_yaw(self, marker):
        if not self._attitude_ready:
            return
        angle = float(marker.angle)
        if not math.isfinite(angle):
            return
        self._last_raw_angle = angle

        mid = int(marker.id)
        if not self._vision_yaw_ready:
            if self._yaw_id != mid:
                self._yaw_id = mid
                self._vyaw_init = []
            self._vyaw_init.append((angle, self._yaw))
            if len(self._vyaw_init) < self.whycon_yaw_init_frames:
                return
            raw = [a for a, _ in self._vyaw_init]
            mean_raw = math.atan2(sum(map(math.sin, raw)), sum(map(math.cos, raw)))
            if math.isfinite(self.whycon_angle_ref):
                self._yaw_ref, self._yaw_ref_src = self.whycon_angle_ref, 'whycon_angle_ref override'
            elif mid in self.yaw_refs:
                self._yaw_ref, self._yaw_ref_src = self.yaw_refs[mid], f'calibration file, ID {mid}'
            else:
                self._yaw_ref = mean_raw
                self._yaw_ref_src = f'ID {mid} not calibrated: zeroed at start'
                if self.use_whycon_yaw:
                    self.get_logger().warn(
                        f'[{self.drone_ns}] no yaw calibration for marker ID {mid}: yaw 0 = heading '
                        'now (drone must face the image top). Run whycode_yaw_calib.')
            offs = [_wrap_angle(self._angle_to_yaw(a) - y) for a, y in self._vyaw_init]
            shift = math.atan2(sum(map(math.sin, offs)), sum(map(math.cos, offs)))
            self._yaw = _wrap_angle(self._yaw + shift)
            self._yaw_corr = _wrap_angle(self._yaw_corr + shift)
            self._yaw_variance = self.whycon_yaw_std ** 2 / len(raw)
            self._vision_yaw_ready = True
            self._vyaw_init = []
            self.get_logger().info(
                f'[{self.drone_ns}] WhyCode heading locked: yaw {math.degrees(self._yaw):+.1f} deg '
                f'(ref {self._yaw_ref:+.3f} rad, {self._yaw_ref_src})')
            return
        if mid != self._yaw_id:
            return

        meas = self._angle_to_yaw(angle)
        self._vision_yaw = meas
        self._vyaw_innov.append(_wrap_angle(meas - self._yaw))
        del self._vyaw_innov[:-self.whycon_yaw_median]
        innovation = sorted(self._vyaw_innov)[len(self._vyaw_innov) // 2]

        if abs(innovation) > self.whycon_yaw_gate:
            self._vyaw_consec_rejects += 1
            if self._vyaw_consec_rejects < self.whycon_yaw_reset_after:
                self._vyaw_rejects += 1
                return
            if self._vyaw_consec_rejects == self.whycon_yaw_reset_after:
                self.get_logger().warn(
                    f'[{self.drone_ns}] heading off by {math.degrees(innovation):+.0f} deg: '
                    're-converging to WhyCode yaw')
            gain = self.whycon_yaw_reconverge_gain
        else:
            self._vyaw_consec_rejects = 0
            gain = self._yaw_variance / (self._yaw_variance + self.whycon_yaw_std ** 2)
            self._yaw_variance = max(1e-8, (1.0 - gain) * self._yaw_variance)
        self._yaw = _wrap_angle(self._yaw + gain * innovation)
        self._yaw_corr = _wrap_angle(self._yaw_corr + gain * innovation)
        self._vyaw_updates += 1

    def _angle_to_yaw(self, angle):
        return _wrap_angle(self.whycon_yaw_sign * (angle - self._yaw_ref))

    def _load_yaw_refs(self, path):
        if not path:
            return {}
        if not os.path.isfile(path) and path.startswith('/ws/src/'):
            alt = os.path.join('/ws/src/drona_swarm', path[len('/ws/src/'):])
            if os.path.isfile(alt):
                path = alt
        if not os.path.isfile(path):
            self.get_logger().warn(f'yaw_refs_file {path} not found: no marker is yaw-calibrated')
            return {}
        import yaml
        with open(path) as fh:
            data = yaml.safe_load(fh) or {}
        refs = {int(k): float(v) for k, v in (data.get('marker_yaw_refs') or {}).items()}
        self.get_logger().info(
            f'yaw calibration for marker IDs {sorted(refs)} from {path}' if refs
            else f'yaw_refs_file {path} has no entries')
        return refs

    def _fuse_depth_at_pixel(self, stamp, u, v):
        depth_msg = self._depth_msg
        if depth_msg.encoding != '32FC1':
            return
        depth = np.frombuffer(depth_msg.data, dtype=np.float32).reshape(
            depth_msg.height, depth_msg.step // 4)[:, :depth_msg.width]
        h, w = depth.shape
        ui, vi = int(round(u)), int(round(v))
        patch = depth[max(0, vi - 2):min(h, vi + 3), max(0, ui - 2):min(w, ui + 3)]
        valid = patch[np.isfinite(patch) & (patch >= self.depth_min) & (patch <= self.depth_max)]
        if valid.size == 0:
            return
        d = float(np.median(valid))
        if self._camera_intrinsics is not None:
            fx, fy, cx, cy = self._camera_intrinsics
        else:
            f = (w / 2.0) / math.tan(self.horizontal_fov / 2.0)
            fx, fy, cx, cy = f, f, w / 2.0, h / 2.0
        wx = self.camera_x + (cy - v) * d / fy
        wy = self.camera_y + (cx - u) * d / fx
        with self._lock:
            off = self._marker_offset_world()
        wx -= off[0]
        wy -= off[1]
        wz = self.camera_height - d - off[2]
        self._apply_measurement('rgbd', stamp, [wx, wy, wz])

    def _publish_state(self):
        with self._lock:
            if self._filter is None:
                return
            stamp = Time(
                nanoseconds=int(self._filter.t * 1e9),
                clock_type=self.get_clock().clock_type,
            ).to_msg()
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = self.world_frame
            odom.child_frame_id = self.body_frame
            position = self._filter.pos
            velocity = self._filter.vel
            odom.pose.pose.position.x = float(position[0])
            odom.pose.pose.position.y = float(position[1])
            odom.pose.pose.position.z = float(position[2])
            qx, qy, qz, qw = _euler_to_quaternion(self._roll, self._pitch, self._yaw)
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = float(velocity[0])
            odom.twist.twist.linear.y = float(velocity[1])
            odom.twist.twist.linear.z = float(velocity[2])
            std = self._filter.pos_std()
            for i in range(3):
                odom.pose.covariance[7 * i] = float(std[i] ** 2)
            self._odom_pub.publish(odom)

            last = self._filter.last_accept_t['whycon']
            vision = Bool()
            vision.data = (self.use_whycon and last is not None
                           and (self._filter.t - last) <= self.vision_timeout)
            self._vision_pub.publish(vision)

            bias = Vector3Stamped()
            bias.header.stamp = stamp
            bias.header.frame_id = self.world_frame
            bias.vector.x, bias.vector.y, bias.vector.z = map(float, self._filter.accel_bias)
            self._bias_pub.publish(bias)

    def _log_status(self):
        with self._lock:
            if self._filter is None:
                return
            pos = self._filter.pos
            vel = self._filter.vel
            sensors = ' '.join(f'{k}={self._updates[k]}/{self._rejects[k]}' for k in self._updates)
            yaw_txt = f'yaw={math.degrees(self._yaw):+.1f}'
            if self.use_whycon_yaw:
                vy = 'n/a' if self._vision_yaw is None else f'{math.degrees(self._vision_yaw):+.1f}'
                raw = 'n/a' if self._last_raw_angle is None else f'{self._last_raw_angle:+.3f}'
                yaw_txt += (f' (cam {vy}, raw_angle {raw} rad, corr {math.degrees(self._yaw_corr):+.1f}, '
                            f'upd {self._vyaw_updates}/{self._vyaw_rejects})')
            self.get_logger().info(
                f'[{self.drone_ns}] pos=({pos[0]:+.2f},{pos[1]:+.2f},{pos[2]:.2f}) '
                f'vel=({vel[0]:+.2f},{vel[1]:+.2f},{vel[2]:+.2f}) {yaw_txt} | {sensors}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = PlutoStateEstimator()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
