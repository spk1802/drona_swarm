#!/usr/bin/env python3
import math
import numpy as np

class SensorFusion:
    def __init__(self):
        self.kp_armed = 0.2
        self.kp_disarmed = 1.6
        self.armed = False
        self.alpha_gyro_lpf = 0.7
        
        self.est_roll = 0.0
        self.est_pitch = 0.0
        self.est_yaw = 0.0
        self.est_alt = 0.0
        self.est_vario = 0.0

        self.gyro_x = 0.0
        self.gyro_y = 0.0
        self.gyro_z = 0.0
        
        self.last_imu_time = None
        self.last_tof_time = None

    def update_imu(self, msg):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_time is None:
            self.last_imu_time = now
            return 0.0
        dt = now - self.last_imu_time
        self.last_imu_time = now
        if dt <= 0.0 or dt > 0.1:
            dt = 0.004

        rx, ry, rz = msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z
        self.gyro_x = self.alpha_gyro_lpf * rx + (1.0 - self.alpha_gyro_lpf) * self.gyro_x
        self.gyro_y = self.alpha_gyro_lpf * ry + (1.0 - self.alpha_gyro_lpf) * self.gyro_y
        self.gyro_z = self.alpha_gyro_lpf * rz + (1.0 - self.alpha_gyro_lpf) * self.gyro_z

        ax, ay, az = msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z
        sin_r, cos_r = math.sin(self.est_roll), math.cos(self.est_roll)
        cos_p, tan_p = math.cos(self.est_pitch), math.tan(self.est_pitch)

        roll_rate = self.gyro_x + (sin_r * tan_p) * self.gyro_y + (cos_r * tan_p) * self.gyro_z
        pitch_rate = cos_r * self.gyro_y - sin_r * self.gyro_z
        yaw_rate = (sin_r / max(abs(cos_p), 1e-3)) * self.gyro_y + (cos_r / max(abs(cos_p), 1e-3)) * self.gyro_z

        roll_gyro = self.est_roll + roll_rate * dt
        pitch_gyro = self.est_pitch + pitch_rate * dt
        self.est_yaw = math.atan2(math.sin(self.est_yaw + yaw_rate * dt), math.cos(self.est_yaw + yaw_rate * dt))

        acc_mag = math.sqrt(ax * ax + ay * ay + az * az)
        k = (self.kp_armed if self.armed else self.kp_disarmed) * dt
        if 9.0 < acc_mag < 10.6:
            accel_roll = math.atan2(ay, az)
            accel_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))
            self.est_roll = (1.0 - k) * roll_gyro + k * accel_roll
            self.est_pitch = (1.0 - k) * pitch_gyro + k * accel_pitch
        else:
            self.est_roll = roll_gyro
            self.est_pitch = pitch_gyro
        return dt

    def update_tof(self, msg):
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if len(msg.ranges) > 0:
            r = msg.ranges[0]
            if math.isfinite(r) and r >= msg.range_min:
                new_alt = r * math.cos(self.est_roll) * math.cos(self.est_pitch)
                if self.last_tof_time is not None and (now - self.last_tof_time) > 1e-4:
                    raw_vario = (new_alt - self.est_alt) / (now - self.last_tof_time)
                    self.est_vario = 0.7 * self.est_vario + 0.3 * raw_vario
                self.est_alt = new_alt
                self.last_tof_time = now
            elif r < msg.range_min or r == -math.inf:
                self.est_alt = 0.0
                self.est_vario = 0.0

    def update_mag(self, msg):
        mx, my, mz = msg.magnetic_field.x, msg.magnetic_field.y, msg.magnetic_field.z
        if mx == 0.0 and my == 0.0 and mz == 0.0:
            return
        cos_r, sin_r = math.cos(self.est_roll), math.sin(self.est_roll)
        cos_p, sin_p = math.cos(self.est_pitch), math.sin(self.est_pitch)
        bx = mx * cos_p + my * sin_r * sin_p + mz * cos_r * sin_p
        by = my * cos_r - mz * sin_r

        if not hasattr(self, 'world_mag_angle') or self.world_mag_angle is None:
            self.world_mag_angle = math.atan2(by, bx)

        mag_yaw = self.world_mag_angle - math.atan2(by, bx)
        yaw_err = math.atan2(math.sin(mag_yaw - self.est_yaw), math.cos(mag_yaw - self.est_yaw))
        self.est_yaw = math.atan2(
            math.sin(self.est_yaw + 0.01 * yaw_err),
            math.cos(self.est_yaw + 0.01 * yaw_err)
        )
