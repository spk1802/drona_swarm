#!/usr/bin/env python3

import math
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
from sensor_msgs.msg import (
    CameraInfo, FluidPressure, Image, Imu, LaserScan, MagneticField)
from whycode_interfaces.msg import MarkerArray

from .adaptive_ekf import AdaptiveEKF, EKFConfig, Measurement, SensorSpec

try:
    import cv2
except ImportError:
    cv2 = None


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


def _quaternion_to_euler(q):
    sinr = 2.0 * (q.w * q.x + q.y * q.z)
    cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return roll, pitch, math.atan2(siny, cosy)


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
        self._rgb_msg = None
        self._depth_msg = None
        self._last_rgbd_pair = None
        self._camera_intrinsics = None
        self._barometer_samples = []
        self._barometer_reference = None
        self._roll = 0.0
        self._pitch = 0.0
        self._yaw = 0.0
        self._yaw_variance = self.imu_yaw_std ** 2
        self._attitude_ready = False
        self._last_imu_stamp = None
        self._last_mag_stamp = None
        self._mag_rejections = 0
        self._mag_updates = 0
        self._updates = dict.fromkeys(
            ('whycon', 'rgbd', 'tof', 'barometer'), 0)
        self._rejects = dict.fromkeys(self._updates, 0)

        self._image_group = MutuallyExclusiveCallbackGroup()
        self._sensor_group = MutuallyExclusiveCallbackGroup()
        self._publish_group = MutuallyExclusiveCallbackGroup()
        qos = qos_profile_sensor_data

        self._odom_pub = self.create_publisher(Odometry, self.output_topic, 10)
        self._bias_pub = self.create_publisher(
            Vector3Stamped, self.bias_topic, 10)
        self.create_subscription(Imu, self.imu_topic, self._on_imu, qos,
                                 callback_group=self._sensor_group)
        self.create_subscription(
            MagneticField, self.mag_topic, self._on_magnetometer, qos,
            callback_group=self._sensor_group)
        self.create_subscription(LaserScan, self.tof_topic, self._on_tof, qos,
                                 callback_group=self._sensor_group)
        self.create_subscription(
            FluidPressure, self.baro_topic, self._on_barometer, qos,
            callback_group=self._sensor_group)
        self.create_subscription(
            MarkerArray, self.whycon_topic, self._on_whycon, qos,
            callback_group=self._sensor_group)
        self.create_subscription(Image, self.rgb_topic, self._on_rgb, qos,
                                 callback_group=self._image_group)
        self.create_subscription(Image, self.depth_topic, self._on_depth, qos,
                                 callback_group=self._image_group)
        self.create_subscription(
            CameraInfo, self.info_topic, self._on_camera_info, qos,
            callback_group=self._image_group)
        self.create_timer(1.0 / self.publish_rate, self._publish_state,
                          callback_group=self._publish_group)
        self.create_timer(
            1.0, self._log_status, callback_group=self._publish_group)
        if self.use_rgbd and cv2 is None:
            self.get_logger().warning(
                'OpenCV unavailable; RGB-D position updates are disabled.')
        self.get_logger().info(
            f'State estimator ready: publishing {self.output_topic}; '
            f'RGB-D updates '
            f'{"enabled" if self.use_rgbd and cv2 else "disabled"}')

    def _declare_parameters(self):
        defaults = {
            'output_topic': '/pluto/state_estimate',
            'bias_topic': '/pluto/state_estimate/accel_bias',
            'world_frame': 'map',
            'body_frame': 'pluto/base_link',
            'imu_topic': '/pluto/imu',
            'mag_topic': '/pluto/magnetic_field',
            'tof_topic': '/pluto/tof',
            'baro_topic': '/pluto/air_pressure',
            'whycon_topic': '/whycode_node/markers',
            'rgb_topic': '/overhead_cam/image',
            'depth_topic': '/overhead_cam/depth_image',
            'info_topic': '/overhead_cam/camera_info',
            'camera_height': 3.0,
            'camera_x': 0.0,
            'camera_y': 0.0,
            'camera_yaw': 0.0,
            'horizontal_fov': 1.21126,
            'depth_min': 0.28,
            'depth_max': 10.0,
            'depth_is_radial': False,
            'max_rgbd_dt': 0.03,
            'use_rgbd': True,
            'use_whycon': True,
            'use_magnetometer': True,
            'imu_includes_gravity': True,
            'gravity': 9.80665,
            'mag_world_x': 6.0e-6,
            'mag_world_y': 2.3e-5,
            'imu_yaw_std': 0.03,
            'mag_yaw_std': 0.20,
            'mag_gate_rad': 1.0,
            'image_dark_threshold': 60,
            'min_blob_area_px': 30,
            'max_blob_fraction': 0.10,
            'baro_ref_samples': 50,
            'publish_rate': 30.0,
            'sigma_a_xy': 1.0,
            'sigma_a_z': 0.8,
            'sigma_bias': 0.02,
            'initial_position_std': 2.0,
            'initial_velocity_std': 0.5,
            'initial_bias_std': 0.2,
            'whycon_std_xy': 0.03,
            'whycon_std_z': 0.08,
            'rgbd_std_xy': 0.10,
            'rgbd_std_z': 0.06,
            'tof_std': 0.04,
            'barometer_std': 0.60,
            'tof_ground_offset': 0.0,
            'history_s': 0.6,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

    def _read_parameters(self):
        p = self.get_parameter
        self.output_topic = p('output_topic').value
        self.bias_topic = p('bias_topic').value
        self.world_frame = p('world_frame').value
        self.body_frame = p('body_frame').value
        self.imu_topic = p('imu_topic').value
        self.mag_topic = p('mag_topic').value
        self.tof_topic = p('tof_topic').value
        self.baro_topic = p('baro_topic').value
        self.whycon_topic = p('whycon_topic').value
        self.rgb_topic = p('rgb_topic').value
        self.depth_topic = p('depth_topic').value
        self.info_topic = p('info_topic').value
        self.camera_height = float(p('camera_height').value)
        self.camera_x = float(p('camera_x').value)
        self.camera_y = float(p('camera_y').value)
        self.camera_yaw = float(p('camera_yaw').value)
        self.horizontal_fov = float(p('horizontal_fov').value)
        self.depth_min = float(p('depth_min').value)
        self.depth_max = float(p('depth_max').value)
        self.depth_is_radial = bool(p('depth_is_radial').value)
        self.max_rgbd_dt = float(p('max_rgbd_dt').value)
        self.use_rgbd = bool(p('use_rgbd').value)
        self.use_whycon = bool(p('use_whycon').value)
        self.use_magnetometer = bool(p('use_magnetometer').value)
        self.imu_includes_gravity = bool(p('imu_includes_gravity').value)
        self.gravity = float(p('gravity').value)
        self.mag_world_x = float(p('mag_world_x').value)
        self.mag_world_y = float(p('mag_world_y').value)
        self.imu_yaw_std = float(p('imu_yaw_std').value)
        self.mag_yaw_std = float(p('mag_yaw_std').value)
        self.mag_gate_rad = float(p('mag_gate_rad').value)
        self.dark_threshold = int(p('image_dark_threshold').value)
        self.min_blob_area = int(p('min_blob_area_px').value)
        self.max_blob_fraction = float(p('max_blob_fraction').value)
        self.baro_ref_samples = max(1, int(p('baro_ref_samples').value))
        self.publish_rate = max(1.0, float(p('publish_rate').value))
        self.tof_ground_offset = float(p('tof_ground_offset').value)
        self.bias_frame = self.world_frame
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
            SensorSpec('tof', 1, np.square([float(p('tof_std').value)]),
                       reset_idx=(2,)),
            SensorSpec(
                'barometer', 1,
                np.square([float(p('barometer_std').value)]),
                reset_idx=(2,),
            ),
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
            self._filter = AdaptiveEKF(self._sensors, self._config, np.zeros(9), stamp)

    def _apply_measurement(self, name, stamp, values):
        self._ensure_filter(stamp)
        result = self._filter.update(
            Measurement(
                name, stamp, np.asarray(values, dtype=float),
                self._models[name]))
        if result.accepted:
            self._updates[name] += 1
        else:
            self._rejects[name] += 1
            if result.reason not in ('gated', 'too_old'):
                self.get_logger().warning(
                    f'{name} measurement rejected: {result.reason}')

    def _on_imu(self, msg):
        stamp = self._stamp(msg)
        with self._lock:
            self._ensure_filter(stamp)
            q = msg.orientation
            q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
            if q_norm > 0.5 and msg.orientation_covariance[0] >= 0.0:
                self._roll, self._pitch, imu_yaw = _quaternion_to_euler(q)
                self._update_yaw(imu_yaw, self.imu_yaw_std ** 2)
                self._attitude_ready = True
            self._last_imu_stamp = stamp

            accel = msg.linear_acceleration
            body_accel = np.array([accel.x, accel.y, accel.z], dtype=float)
            world_accel = self._body_to_world(body_accel)
            if self.imu_includes_gravity:
                world_accel[2] -= self.gravity
            self._filter.advance(stamp, world_accel)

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

    def _update_yaw(self, measurement, variance):
        if not self._attitude_ready:
            self._yaw = measurement
            self._yaw_variance = variance
            return True
        innovation = _wrap_angle(measurement - self._yaw)
        measurement_variance = max(float(variance), 1e-8)
        if (abs(innovation) > self.mag_gate_rad
                and variance > self.imu_yaw_std ** 2):
            self._mag_rejections += 1
            return False
        gain = self._yaw_variance / (self._yaw_variance + measurement_variance)
        self._yaw = _wrap_angle(self._yaw + gain * innovation)
        self._yaw_variance = max(1e-8, (1.0 - gain) * self._yaw_variance)
        return True

    def _on_magnetometer(self, msg):
        if not self.use_magnetometer or not self._attitude_ready:
            return
        stamp = self._stamp(msg)
        with self._lock:
            if (self._last_mag_stamp is not None
                    and stamp <= self._last_mag_stamp):
                return
            self._last_mag_stamp = stamp
            m = msg.magnetic_field
            mx, my, mz = m.x, m.y, m.z
            cr, sr = math.cos(self._roll), math.sin(self._roll)
            cp, sp = math.cos(self._pitch), math.sin(self._pitch)
            level_x = cp * mx + sp * sr * my + sp * cr * mz
            level_y = cr * my - sr * mz
            if math.hypot(level_x, level_y) < 1e-9:
                return
            field_heading = math.atan2(self.mag_world_y, self.mag_world_x)
            mag_yaw = _wrap_angle(field_heading - math.atan2(level_y, level_x))
            if self._update_yaw(mag_yaw, self.mag_yaw_std ** 2):
                self._mag_updates += 1

    def _on_tof(self, msg):
        if not msg.ranges:
            return
        value = float(msg.ranges[0])
        invalid = (
            not math.isfinite(value)
            or value < msg.range_min
            or value > msg.range_max)
        if invalid:
            return
        stamp = self._stamp(msg)
        with self._lock:
            height = value * math.cos(self._roll) * math.cos(self._pitch)
            height -= self.tof_ground_offset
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
                    self._barometer_reference = float(
                        np.mean(self._barometer_samples))
                    self.get_logger().info(
                        'Barometer reference set to '
                        f'{self._barometer_reference:.1f} Pa')
                return
            height = (
                (self._barometer_reference - pressure)
                / (1.225 * self.gravity))
            self._apply_measurement('barometer', stamp, [height])

    def _on_whycon(self, msg):
        if not self.use_whycon or not msg.markers:
            return
        stamp = self._stamp(msg)
        marker = msg.markers[0].position.position
        position = [marker.z, -marker.y, self.camera_height - marker.x]
        with self._lock:
            self._apply_measurement('whycon', stamp, position)

    def _on_camera_info(self, msg):
        with self._lock:
            valid_intrinsics = msg.k[0] > 0.0 and msg.k[4] > 0.0
            if self._camera_intrinsics is None and valid_intrinsics:
                self._camera_intrinsics = (
                    msg.k[0], msg.k[4], msg.k[2], msg.k[5])
                self.get_logger().info(
                    f'Camera intrinsics fx={msg.k[0]:.1f}, fy={msg.k[4]:.1f}, '
                    f'cx={msg.k[2]:.1f}, cy={msg.k[5]:.1f}')

    def _on_rgb(self, msg):
        with self._lock:
            self._rgb_msg = msg
        self._try_rgbd_update()

    def _on_depth(self, msg):
        with self._lock:
            self._depth_msg = msg
        self._try_rgbd_update()

    def _try_rgbd_update(self):
        if not self.use_rgbd or cv2 is None:
            return
        with self._lock:
            if self._rgb_msg is None or self._depth_msg is None:
                return
            rgb_msg, depth_msg = self._rgb_msg, self._depth_msg
            intrinsics = self._camera_intrinsics
        rgb_stamp, depth_stamp = self._stamp(rgb_msg), self._stamp(depth_msg)
        if abs(rgb_stamp - depth_stamp) > self.max_rgbd_dt:
            return
        pair = (rgb_stamp, depth_stamp)
        with self._lock:
            if pair == self._last_rgbd_pair:
                return
            self._last_rgbd_pair = pair
        if (rgb_msg.width != depth_msg.width
                or rgb_msg.height != depth_msg.height):
            return
        if rgb_msg.encoding not in ('rgb8', 'bgr8'):
            return

        rgb = np.frombuffer(rgb_msg.data, dtype=np.uint8)
        if (rgb_msg.step < rgb_msg.width * 3
                or rgb.size != rgb_msg.height * rgb_msg.step):
            return
        rgb = rgb.reshape(rgb_msg.height, rgb_msg.step)
        rgb = rgb[:, :rgb_msg.width * 3].reshape(
            rgb_msg.height, rgb_msg.width, 3)
        gray_code = (
            cv2.COLOR_RGB2GRAY if rgb_msg.encoding == 'rgb8'
            else cv2.COLOR_BGR2GRAY)
        gray = cv2.cvtColor(rgb, gray_code)
        mask = (gray < self.dark_threshold).astype(np.uint8)
        count, _, stats, centers = cv2.connectedComponentsWithStats(
            mask, connectivity=8)
        if count <= 1:
            return
        areas = stats[1:, cv2.CC_STAT_AREA]
        index = 1 + int(np.argmax(areas))
        area = int(stats[index, cv2.CC_STAT_AREA])
        max_area = rgb_msg.width * rgb_msg.height * self.max_blob_fraction
        if area < self.min_blob_area or area > max_area:
            return
        u, v = centers[index]

        if depth_msg.encoding == '32FC1':
            dtype, scale = np.dtype(np.float32), 1.0
        elif depth_msg.encoding == '16UC1':
            dtype, scale = np.dtype(np.uint16), 0.001
        else:
            return
        dtype = dtype.newbyteorder('>' if depth_msg.is_bigendian else '<')
        if depth_msg.step < depth_msg.width * dtype.itemsize:
            return
        depth_data = np.frombuffer(depth_msg.data, dtype=dtype)
        expected_depth_size = depth_msg.height * depth_msg.step
        if depth_data.size * dtype.itemsize != expected_depth_size:
            return
        depth = depth_data.reshape(
            depth_msg.height, depth_msg.step // dtype.itemsize)
        depth = depth[:, :depth_msg.width]
        depth = depth.astype(np.float32) * scale

        h, w = depth.shape
        fx, fy, cx, cy = intrinsics or self._default_intrinsics(w, h)
        ui, vi = int(round(u)), int(round(v))
        patch = depth[
            max(0, vi - 2):min(h, vi + 3),
            max(0, ui - 2):min(w, ui + 3),
        ]
        valid = patch[np.isfinite(patch)
                      & (patch >= self.depth_min) & (patch <= self.depth_max)]
        if valid.size == 0:
            return
        distance = float(np.median(valid))
        axis_depth = distance
        if self.depth_is_radial:
            axis_depth /= math.sqrt(
                1.0 + ((u - cx) / fx) ** 2 + ((v - cy) / fy) ** 2)
        camera_x = (cy - v) * axis_depth / fy
        camera_y = (cx - u) * axis_depth / fx
        cos_yaw, sin_yaw = math.cos(self.camera_yaw), math.sin(self.camera_yaw)
        world_x = self.camera_x + cos_yaw * camera_x - sin_yaw * camera_y
        world_y = self.camera_y + sin_yaw * camera_x + cos_yaw * camera_y
        world_z = self.camera_height - axis_depth
        with self._lock:
            self._apply_measurement(
                'rgbd', 0.5 * (rgb_stamp + depth_stamp),
                [world_x, world_y, world_z])

    def _default_intrinsics(self, width, height):
        focal = (width / 2.0) / math.tan(self.horizontal_fov / 2.0)
        return focal, focal, width / 2.0, height / 2.0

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
            qx, qy, qz, qw = _euler_to_quaternion(
                self._roll, self._pitch, self._yaw)
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = float(velocity[0])
            odom.twist.twist.linear.y = float(velocity[1])
            odom.twist.twist.linear.z = float(velocity[2])
            covariance = self._filter.P
            for row, state_row in enumerate((0, 1, 2)):
                for col, state_col in enumerate((0, 1, 2)):
                    odom.pose.covariance[row * 6 + col] = float(
                        covariance[state_row, state_col])
                    odom.twist.covariance[row * 6 + col] = float(
                        covariance[state_row + 3, state_col + 3])
            orientation_variance = self.imu_yaw_std ** 2
            odom.pose.covariance[21] = orientation_variance
            odom.pose.covariance[28] = orientation_variance
            odom.pose.covariance[35] = max(0.0, self._yaw_variance)
            self._odom_pub.publish(odom)

            bias = Vector3Stamped()
            bias.header.stamp = stamp
            bias.header.frame_id = self.bias_frame
            bias.vector.x, bias.vector.y, bias.vector.z = map(
                float, self._filter.accel_bias)
            self._bias_pub.publish(bias)

    def _log_status(self):
        with self._lock:
            if self._filter is None:
                return
            sensors = ' '.join(
                f'{name}={self._updates[name]}/{self._rejects[name]}'
                for name in self._updates)
            bias = self._filter.accel_bias
            self.get_logger().info(
                f'updates/rejects {sensors}; mag={self._mag_updates}/'
                f'{self._mag_rejections}; Qx={self._filter.q_scale:.2f}; '
                f'accel_bias=({bias[0]:.3f}, {bias[1]:.3f}, {bias[2]:.3f})')

    def destroy_node(self):
        super().destroy_node()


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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
