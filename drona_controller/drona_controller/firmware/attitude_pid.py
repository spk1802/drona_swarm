#!/usr/bin/env python3
import math
import numpy as np

class AttitudePIDController:
    def __init__(self, mass=0.0540, gravity=9.8, kf=8.54858e-07, hover_pwm=1500.0):
        self.mass = mass
        self.hover_pwm = hover_pwm
        self.gravity = gravity
        self.kf = kf
        

        self.kp_angle_roll, self.kp_angle_pitch = 6.0, 6.0
        self.kp_rate_roll, self.ki_rate_roll, self.kd_rate_roll = 30.0, 8.0, 0.6
        self.kp_rate_pitch, self.ki_rate_pitch, self.kd_rate_pitch = 30.0, 8.0, 0.6
        self.kp_rate_yaw, self.ki_rate_yaw = 30.0, 5.0

        self.alpha_d = 0.25
        self.d_roll = 0.0
        self.d_pitch = 0.0
        self.max_u_yaw = 80.0

        self.i_rate_roll = 0.0
        self.i_rate_pitch = 0.0
        self.i_rate_yaw = 0.0
        self.max_i_rate = 15.0

        self.prev_gyro_x = 0.0
        self.prev_gyro_y = 0.0

        self.omega_idle = 120.0
        self.omega_max = 2500.0

    def reset(self):
        self.i_rate_roll = 0.0
        self.i_rate_pitch = 0.0
        self.i_rate_yaw = 0.0
        self.prev_gyro_x = 0.0
        self.prev_gyro_y = 0.0
        self.d_roll = 0.0
        self.d_pitch = 0.0

    def compute_motors(self, des_roll, des_pitch, des_yaw_rate, throttle_pwm,
                       est_roll, est_pitch, gyro_x, gyro_y, gyro_z, dt):
        des_rate_roll = self.kp_angle_roll * (des_roll - est_roll)
        des_rate_pitch = self.kp_angle_pitch * (des_pitch - est_pitch)

        err_rate_roll = des_rate_roll - gyro_x
        err_rate_pitch = des_rate_pitch - gyro_y
        err_rate_yaw = des_yaw_rate - gyro_z

        self.i_rate_roll = float(np.clip(self.i_rate_roll + err_rate_roll * dt, -self.max_i_rate, self.max_i_rate))
        self.i_rate_pitch = float(np.clip(self.i_rate_pitch + err_rate_pitch * dt, -self.max_i_rate, self.max_i_rate))
        self.i_rate_yaw = float(np.clip(self.i_rate_yaw + err_rate_yaw * dt, -self.max_i_rate, self.max_i_rate))

        self.d_roll += self.alpha_d * (-(gyro_x - self.prev_gyro_x) / dt - self.d_roll)
        self.d_pitch += self.alpha_d * (-(gyro_y - self.prev_gyro_y) / dt - self.d_pitch)
        d_rate_roll, d_rate_pitch = self.d_roll, self.d_pitch
        self.prev_gyro_x = gyro_x
        self.prev_gyro_y = gyro_y

        u_roll = self.kp_rate_roll * err_rate_roll + self.ki_rate_roll * self.i_rate_roll + self.kd_rate_roll * d_rate_roll
        u_pitch = self.kp_rate_pitch * err_rate_pitch + self.ki_rate_pitch * self.i_rate_pitch + self.kd_rate_pitch * d_rate_pitch
        u_yaw = self.kp_rate_yaw * err_rate_yaw + self.ki_rate_yaw * self.i_rate_yaw
        u_yaw = float(np.clip(u_yaw, -self.max_u_yaw, self.max_u_yaw))

        frac = (throttle_pwm - 1000.0) / (self.hover_pwm - 1000.0)
        total_thrust = self.mass * self.gravity * max(0.0, frac)
        base_omega = math.sqrt(max(total_thrust, 0.0) / 4.0 / self.kf)

        rp = np.array([-u_roll - u_pitch, u_roll + u_pitch, u_roll - u_pitch, -u_roll + u_pitch])
        yw = np.array([-u_yaw, -u_yaw, u_yaw, u_yaw])
        base_omega = float(np.clip(base_omega, self.omega_idle, self.omega_max))
        headroom = min(base_omega - self.omega_idle, self.omega_max - base_omega)
        span = np.max(np.abs(rp))
        if span > headroom:
            rp *= headroom / span
        yaw_room = headroom - np.max(np.abs(rp))
        if np.max(np.abs(yw)) > yaw_room:
            yw *= max(0.0, yaw_room) / max(np.max(np.abs(yw)), 1e-6)
        w = np.clip(base_omega + rp + yw, self.omega_idle, self.omega_max)
        return [float(v) for v in w]
