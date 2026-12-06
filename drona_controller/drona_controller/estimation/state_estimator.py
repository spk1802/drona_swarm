#!/usr/bin/env python3

import math
import threading
import numpy as np
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool
from sensor_msgs.msg import (
    CameraInfo, FluidPressure, Image, Imu, LaserScan, MagneticField)
from whycode_interfaces.msg import MarkerArray

from drona_controller.estimation.adaptive_ekf import (
    AdaptiveEKF, EKFConfig, Measurement, SensorSpec)
from drona_controller.estimation.yaw_ekf import YawEKF, wrap_angle
from drona_controller.tools.ros_runtime import check_clock_source, spin_parallel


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
        self._yaw_ekf = YawEKF(
            gyro_noise=self.yaw_gyro_noise,
            bias_random_walk=self.yaw_bias_random_walk,
            initial_bias_std=self.yaw_initial_bias_std,
            gate_sigma=self.yaw_gate_sigma,
        )
        self._attitude_ready = False
        self._last_imu_stamp = None
        self._next_predict_stamp = None
        self._last_mag_stamp = None
        self._fc_yaw0 = None
        self._fc_yaw_offset = None
        self._last_fc_yaw_relative = None
        self._mag_yaw_offset = None
        self._last_mag_yaw_raw = None
        self._last_yaw_observation_stamp = None
        self._yaw_world_aligned = False
        self._last_whycon_xy = None

        self._mag_rejections = 0
        self._mag_updates = 0
        self._whycode_yaw_updates = 0
        self._fc_yaw_updates = 0
        self._updates = dict.fromkeys(('whycon', 'rgbd', 'tof', 'barometer'), 0)
        self._rejects = dict.fromkeys(self._updates, 0)

        self._image_group = MutuallyExclusiveCallbackGroup()
        self._sensor_group = MutuallyExclusiveCallbackGroup()
        self._publish_group = MutuallyExclusiveCallbackGroup()
        qos = qos_profile_sensor_data

        self._odom_pub = self.create_publisher(Odometry, self.output_topic, 10)
        self._bias_pub = self.create_publisher(Vector3Stamped, self.bias_topic, 10)
        self._vision_pub = self.create_publisher(Bool, self.vision_topic, 10)
        self._yaw_pub = self.create_publisher(
            Vector3Stamped, f'/{self.drone_ns}/state_estimate/yaw', 10)
        self._yaw_valid_pub = self.create_publisher(
            Bool, f'/{self.drone_ns}/state_estimate/yaw_valid', 10)
        self._yaw_world_aligned_pub = self.create_publisher(
            Bool, f'/{self.drone_ns}/state_estimate/yaw_world_aligned', 10)

        self.create_subscription(
            Imu, self.imu_topic, self._on_imu, qos, callback_group=self._sensor_group)
        if self.attitude_source == 'fc':
            self.create_subscription(
                Vector3Stamped, f'/{self.drone_ns}/magis_attitude_deg', self._on_fc_attitude,
                qos, callback_group=self._sensor_group)
        self.create_subscription(
            MagneticField, self.mag_topic, self._on_magnetometer, qos,
            callback_group=self._sensor_group)
        if self.use_tof:
            self.create_subscription(
                LaserScan, self.tof_topic, self._on_tof, qos, callback_group=self._sensor_group)
        if self.use_barometer:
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

        check_clock_source(self)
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
            'use_tof': False,
            'use_barometer': False,
            'use_whycode_yaw': False,
            'use_magnetometer': True,
            'attitude_source': 'internal',
            'zero_fc_yaw_at_start': True,
            'allow_unmatched_single_marker': True,
            'use_imu_accel': True,
            'imu_includes_gravity': True,
            'gravity': 9.8,
            'mag_yaw_std': 0.20,
            'mag_gate_rad': 1.0,
            'whycode_yaw_sign': 1.0,
            'whycode_yaw_offset': 0.0,
            'whycode_yaw_std': 0.10,
            'fc_yaw_std': 0.15,
            'yaw_gyro_noise': 0.03,
            'yaw_bias_random_walk': 0.002,
            'yaw_initial_bias_std': 0.1,
            'yaw_gate_sigma': 4.0,
            'yaw_timeout': 0.5,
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
            'history_s': 0.6,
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
        self.use_tof = bool(p('use_tof').value)
        self.use_barometer = bool(p('use_barometer').value)
        self.use_whycode_yaw = bool(p('use_whycode_yaw').value)
        self.allow_unmatched_single_marker = bool(
            p('allow_unmatched_single_marker').value)
        self.use_magnetometer = bool(p('use_magnetometer').value)
        self.attitude_source = p('attitude_source').value
        self.zero_fc_yaw = bool(p('zero_fc_yaw_at_start').value)
        self.use_imu_accel = bool(p('use_imu_accel').value)
        if self.attitude_source == 'fc':
            self.use_magnetometer = False
        self.imu_includes_gravity = bool(p('imu_includes_gravity').value)
        self.gravity = float(p('gravity').value)
        self.mag_yaw_std = float(p('mag_yaw_std').value)
        self.mag_gate_rad = float(p('mag_gate_rad').value)
        self.whycode_yaw_sign = float(p('whycode_yaw_sign').value)
        self.whycode_yaw_offset = float(p('whycode_yaw_offset').value)
        self.whycode_yaw_std = float(p('whycode_yaw_std').value)
        self.fc_yaw_std = float(p('fc_yaw_std').value)
        self.yaw_gyro_noise = float(p('yaw_gyro_noise').value)
        self.yaw_bias_random_walk = float(p('yaw_bias_random_walk').value)
        self.yaw_initial_bias_std = float(p('yaw_initial_bias_std').value)
        self.yaw_gate_sigma = float(p('yaw_gate_sigma').value)
        self.yaw_timeout = float(p('yaw_timeout').value)
        if self.whycode_yaw_sign not in (-1.0, 1.0):
            raise ValueError('whycode_yaw_sign must be either -1.0 or 1.0')
        if not math.isfinite(self.whycode_yaw_offset):
            raise ValueError('whycode_yaw_offset must be finite')
        if (not math.isfinite(self.whycode_yaw_std)
                or self.whycode_yaw_std <= 0.0):
            raise ValueError('whycode_yaw_std must be finite and positive')
        if not math.isfinite(self.fc_yaw_std) or self.fc_yaw_std <= 0.0:
            raise ValueError('fc_yaw_std must be finite and positive')
        if not math.isfinite(self.yaw_timeout) or self.yaw_timeout <= 0.0:
            raise ValueError('yaw_timeout must be finite and positive')
        self.baro_ref_samples = max(1, int(p('baro_ref_samples').value))
        self.publish_rate = max(1.0, float(p('publish_rate').value))
        rate = float(p('predict_rate').value)
        self.predict_period = 1.0 / rate if rate > 0.0 else 0.0
        self.tof_ground_offset = float(p('tof_ground_offset').value)
        self.marker_match_radius = float(p('marker_match_radius').value)

        self._config = EKFConfig(
            sigma_a_xy=float(p('sigma_a_xy').value),
            sigma_a_z=float(p('sigma_a_z').value),
            sigma_bias=float(p('sigma_bias').value),
            p0_pos=float(p('initial_position_std').value),
            p0_vel=float(p('initial_velocity_std').value),
            p0_bias=float(p('initial_bias_std').value),
            history_s=float(p('history_s').value),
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
            gx, gy, gz = (
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
            )
            self._gyro_x = 0.7 * gx + 0.3 * self._gyro_x
            self._gyro_y = 0.7 * gy + 0.3 * self._gyro_y
            self._gyro_z = 0.7 * gz + 0.3 * self._gyro_z

            sin_r, cos_r = math.sin(self._roll), math.cos(self._roll)
            cos_p = math.cos(self._pitch)
            yaw_rate = (
                (sin_r / max(abs(cos_p), 1e-3)) * self._gyro_y
                + (cos_r / max(abs(cos_p), 1e-3)) * self._gyro_z
            )
            self._yaw_ekf.predict(yaw_rate, dt)
            self._yaw = self._yaw_ekf.yaw

            if self.attitude_source == 'fc':
                if not self._attitude_ready:
                    return
                self._predict(stamp, ax, ay, az)
                return

            tan_p = math.tan(self._pitch)

            roll_rate = self._gyro_x + (sin_r * tan_p) * self._gyro_y + (cos_r * tan_p) * self._gyro_z
            pitch_rate = cos_r * self._gyro_y - sin_r * self._gyro_z

            roll_gyro = self._roll + roll_rate * dt
            pitch_gyro = self._pitch + pitch_rate * dt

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
            self._last_fc_yaw_relative = wrap_angle(yaw - self._fc_yaw0)
            if self._fc_yaw_offset is None:
                self._fc_yaw_offset = (
                    wrap_angle(self._yaw - self._last_fc_yaw_relative)
                    if self._yaw_world_aligned else 0.0
                )
            measured_yaw = wrap_angle(
                self._last_fc_yaw_relative + self._fc_yaw_offset)
            if self._observe_yaw(
                    measured_yaw, self.fc_yaw_std, self._stamp(msg)):
                self._fc_yaw_updates += 1
            self._attitude_ready = True
            self._yaw = self._yaw_ekf.yaw

    def _observe_yaw(self, measurement, measurement_std, stamp):
        if not self._yaw_ekf.initialized:
            self._yaw_ekf.initialize(measurement, measurement_std)
            accepted = True
        else:
            accepted = self._yaw_ekf.update(measurement, measurement_std)
        if accepted:
            self._last_yaw_observation_stamp = stamp
            self._yaw = self._yaw_ekf.yaw
        return accepted

    def _on_whycode_yaw(self, marker, stamp):
        if not self.use_whycode_yaw or not math.isfinite(float(marker.angle)):
            return

        measured_yaw = wrap_angle(
            self.whycode_yaw_sign * float(marker.angle)
            + self.whycode_yaw_offset)
        if not self._yaw_world_aligned:
            self._yaw_ekf.set_reference(measured_yaw, self.whycode_yaw_std)
            if self._last_mag_yaw_raw is not None:
                self._mag_yaw_offset = wrap_angle(
                    measured_yaw + self._last_mag_yaw_raw)
            if self._last_fc_yaw_relative is not None:
                self._fc_yaw_offset = wrap_angle(
                    measured_yaw - self._last_fc_yaw_relative)
            self._yaw_world_aligned = True
            self._last_yaw_observation_stamp = stamp
            self._yaw = self._yaw_ekf.yaw
            self._whycode_yaw_updates += 1
            return

        if self._observe_yaw(
                measured_yaw, self.whycode_yaw_std, stamp):
            self._whycode_yaw_updates += 1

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
        else:
            world_accel = np.zeros(3)
        self._filter.advance(stamp, world_accel)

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

            raw_yaw = math.atan2(level_y, level_x)
            self._last_mag_yaw_raw = raw_yaw
            if self._mag_yaw_offset is None:
                if self._yaw_world_aligned:
                    self._mag_yaw_offset = wrap_angle(
                        self._yaw_ekf.yaw + raw_yaw)
                else:
                    self._mag_yaw_offset = raw_yaw
            mag_yaw = wrap_angle(self._mag_yaw_offset - raw_yaw)
            if abs(wrap_angle(mag_yaw - self._yaw)) > self.mag_gate_rad:
                self._mag_rejections += 1
                return
            if self._observe_yaw(mag_yaw, self.mag_yaw_std, stamp):
                self._mag_updates += 1
            else:
                self._mag_rejections += 1

    def _on_tof(self, msg):
        if not msg.ranges:
            return
        value = float(msg.ranges[0])
        if not math.isfinite(value) or value < msg.range_min or value > msg.range_max:
            return
        stamp = self._stamp(msg)
        with self._lock:
            height = value * math.cos(self._roll) * math.cos(self._pitch) - self.tof_ground_offset
            self._apply_measurement('tof', stamp, [height])

    def _on_barometer(self, msg):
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
        if (not msg.markers
                or not (self.use_whycon or self.use_whycode_yaw)):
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

            unambiguous_initial_marker = (
                self.allow_unmatched_single_marker
                and self._last_whycon_xy is None
                and len(msg.markers) == 1
            )
            if (best_marker is None
                    or (best_dist > radius and not unambiguous_initial_marker)):
                return

            self._on_whycode_yaw(best_marker, stamp)
            if self.use_whycon:
                self._apply_measurement('whycon', stamp, best_xyz)
                self._last_whycon_xy = (best_xyz[0], best_xyz[1])

                if self.use_rgbd and self._depth_msg is not None:
                    self._fuse_depth_at_pixel(stamp, best_marker.u, best_marker.v)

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
            odom.pose.covariance[35] = self._yaw_ekf.yaw_variance
            self._odom_pub.publish(odom)

            yaw_msg = Vector3Stamped()
            yaw_msg.header.stamp = stamp
            yaw_msg.header.frame_id = self.world_frame
            yaw_msg.vector.z = float(self._yaw)
            self._yaw_pub.publish(yaw_msg)

            last = self._filter.last_accept_t['whycon']
            vision = Bool()
            vision.data = (self.use_whycon and last is not None
                           and (self._filter.t - last) <= self.vision_timeout)
            self._vision_pub.publish(vision)

            now = self.get_clock().now().nanoseconds * 1e-9
            yaw_recent = (
                self._last_yaw_observation_stamp is not None
                and 0.0 <= now - self._last_yaw_observation_stamp
                <= self.yaw_timeout
            )
            yaw_valid = (
                self._yaw_ekf.initialized
                and yaw_recent
                and (not self.use_whycode_yaw or self._yaw_world_aligned)
            )
            yaw_valid_msg = Bool()
            yaw_valid_msg.data = yaw_valid
            self._yaw_valid_pub.publish(yaw_valid_msg)
            yaw_aligned_msg = Bool()
            yaw_aligned_msg.data = self._yaw_world_aligned
            self._yaw_world_aligned_pub.publish(yaw_aligned_msg)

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
            self.get_logger().info(
                f'[{self.drone_ns}] pos=({pos[0]:+.2f},{pos[1]:+.2f},{pos[2]:.2f}) '
                f'vel=({vel[0]:+.2f},{vel[1]:+.2f},{vel[2]:+.2f}) '
                f'yaw={math.degrees(self._yaw):+.1f}deg '
                f'yaw_sigma={math.degrees(math.sqrt(self._yaw_ekf.yaw_variance)):.1f}deg '
                f'yaw_aligned={self._yaw_world_aligned} '
                f'yaw_updates={self._whycode_yaw_updates}/'
                f'{self._mag_updates}/{self._fc_yaw_updates} | {sensors}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = PlutoStateEstimator()
    spin_parallel(node, num_threads=3)


if __name__ == '__main__':
    main()
