#!/usr/bin/env python3
import math
import rclpy
from std_msgs.msg import Float64MultiArray

from magis_ros_controller.pluto_stabilizer import (HOLD, LAND, TAKEOFF, PlutoOuterLoopPID,
                                                   clamp)

AXES = ('x', 'y', 'z')


class PlutoOuterLoopAPID(PlutoOuterLoopPID):
    def __init__(self):
        try:
            super().__init__('pluto_outer_loop_apid')
        except TypeError:
            super().__init__()

        params = {
            'apid_law': 'corrected',
            'apid_lambda_1': 4.0, 'apid_lambda_2': 1.0,
            'apid_gamma_p': 0.02, 'apid_gamma_i': 0.002, 'apid_gamma_d': 0.001,
            'apid_gamma_delta': 0.05,
            'apid_sigma': 0.02,
            'apid_gain_range': 0.5,
            'apid_deadband': 0.2,
            'apid_min_z': 0.15,
            'apid_err_scale_xy': 0.05, 'apid_int_scale_xy': 0.05, 'apid_vel_scale_xy': 0.10,
            'apid_err_scale_z': 0.05, 'apid_int_scale_z': 0.05, 'apid_vel_scale_z': 0.10,
            'apid_delta_scale_xy': 50.0, 'apid_delta_max_xy': 50.0,
            'apid_delta_scale_z': 0.10, 'apid_delta_max_z': 0.10,
        }
        for name, value in params.items():
            self.declare_parameter(name, value)
        self.law = str(self.get_parameter('apid_law').value)
        if self.law not in ('original', 'corrected'):
            raise ValueError(f"apid_law must be 'original' or 'corrected', got '{self.law}'")
        p = lambda n: float(self.get_parameter(n).value)  # noqa: E731
        self.lam1, self.lam2 = p('apid_lambda_1'), p('apid_lambda_2')
        self.gammas = (p('apid_gamma_p'), p('apid_gamma_i'), p('apid_gamma_d'))
        self.gamma_delta = p('apid_gamma_delta')
        self.sigma = p('apid_sigma')
        self.gain_range = p('apid_gain_range')
        self.deadband = p('apid_deadband')
        self.min_z = p('apid_min_z')

        nominal = {'x': (self.kp_xy, self.ki_xy, self.kd_xy),
                   'y': (self.kp_xy, self.ki_xy, self.kd_xy),
                   'z': (self.kp_z, self.ki_z, self.kd_z)}
        self.k0 = {a: list(nominal[a]) for a in AXES}
        self.k_hat = {a: list(nominal[a]) for a in AXES}
        self.delta = {a: 0.0 for a in AXES}
        self.s_last = {a: 0.0 for a in AXES}
        sfx = {'x': 'xy', 'y': 'xy', 'z': 'z'}
        self.scales = {a: (p(f'apid_err_scale_{sfx[a]}'), p(f'apid_int_scale_{sfx[a]}'),
                           p(f'apid_vel_scale_{sfx[a]}')) for a in AXES}
        self.delta_scale = {a: p(f'apid_delta_scale_{sfx[a]}') for a in AXES}
        self.delta_max = {a: p(f'apid_delta_max_{sfx[a]}') for a in AXES}
        self.adapting = False

        ns = getattr(self, 'drone_ns', '').strip('/')
        topic_name = f'/{ns}/apid_gains' if ns else '/apid_gains'
        self.gains_pub = self.create_publisher(Float64MultiArray, topic_name, 10)
        ns_tag = f'[{self.drone_ns}] ' if getattr(self, 'drone_ns', '') else ''
        self.get_logger().info(
            f'{ns_tag}APID outer loop ({self.law} law): gamma={self.gammas}, '
            f'gamma_delta={self.gamma_delta}, sigma={self.sigma}, range=+-{self.gain_range:.0%}')

    def set_mode(self, mode, reason=''):
        super().set_mode(mode, reason)
        self.on_mode_change(mode)

    def on_mode_change(self, mode):
        if mode in (TAKEOFF, LAND):
            for a in AXES:
                self.delta[a] = 0.0

    def axis_u(self, axis, e, q, d):
        kp, ki, kd = self.k_hat[axis]
        u = kp * e + ki * q + kd * d + self.delta[axis]

        es, qs, ds = self.scales[axis]
        e_n, q_n, d_n = e / es, q / qs, d / ds
        s = d_n + self.lam1 * e_n + self.lam2 * q_n
        self.s_last[axis] = s
        self.adapting = (self.mode == HOLD and getattr(self, 'vision_ok', False)
                         and (self.curr_z is not None and self.curr_z > self.min_z))
        if self.adapting:
            dt = self.dt
            on = abs(s) >= self.deadband
            sign = 1.0 if self.law == 'corrected' else -1.0
            k0 = self.k0[axis]
            terms = (e_n, q_n, d_n)
            for j in range(3):
                drive = sign * self.gammas[j] * k0[j] * s * terms[j] if on else 0.0
                k = self.k_hat[axis][j] + dt * (drive - self.sigma * (self.k_hat[axis][j] - k0[j]))
                lo, hi = k0[j] * (1.0 - self.gain_range), k0[j] * (1.0 + self.gain_range)
                self.k_hat[axis][j] = clamp(k, min(lo, hi), max(lo, hi))
            use_delta = self.law == 'original'
            drive = self.gamma_delta * self.delta_scale[axis] * s if (on and use_delta) else 0.0
            dm = self.delta_max[axis]
            self.delta[axis] = clamp(
                self.delta[axis] + dt * (drive - self.sigma * self.delta[axis]), -dm, dm)
        return u

    def position_step(self):
        dt = self.dt
        err_x_w = self.target_x - self.curr_x
        err_y_w = self.target_y - self.curr_y
        err_z = self.setpoint_z - self.curr_z

        cos_y = math.cos(self.yaw)
        sin_y = math.sin(self.yaw)
        err_x_body = cos_y * err_x_w + sin_y * err_y_w
        err_y_body = -sin_y * err_x_w + cos_y * err_y_w
        vx_body = cos_y * self.vx + sin_y * self.vy
        vy_body = -sin_y * self.vx + cos_y * self.vy

        if self.curr_z is not None and self.curr_z > 0.15:
            self.int_x = clamp(self.int_x + err_x_body * dt, -1.0, 1.0)
            self.int_y = clamp(self.int_y + err_y_body * dt, -1.0, 1.0)
            self.int_z = clamp(self.int_z + err_z * dt, -1.5, 1.5)

        u_x = self.axis_u('x', err_x_body, self.int_x, -vx_body)
        u_y = self.axis_u('y', err_y_body, self.int_y, -vy_body)
        u_z = self.axis_u('z', err_z, self.int_z, -self.vz)

        rc_pitch = 1500.0 + u_x
        rc_roll = 1500.0 - u_y
        rc_throttle = self.hover_throttle + u_z

        err_yaw = math.atan2(math.sin(self.target_yaw - self.yaw), math.cos(self.target_yaw - self.yaw))
        rc_yaw = 1500.0 - (self.kp_yaw * err_yaw)

        lim = self.max_tilt_rc
        self.publish_rc(
            clamp(rc_roll, 1500 - lim, 1500 + lim),
            clamp(rc_pitch, 1500 - lim, 1500 + lim),
            clamp(rc_yaw, 1500 - self.max_yaw_rc, 1500 + self.max_yaw_rc),
            clamp(rc_throttle, self.throttle_min, self.throttle_max),
            1500,
        )

        data = []
        for a in AXES:
            data += self.k_hat[a] + [self.delta[a]]
        data += [self.s_last[a] for a in AXES] + [1.0 if self.adapting else 0.0]
        self.gains_pub.publish(Float64MultiArray(data=data))


def main(args=None):
    rclpy.init(args=args)
    node = PlutoOuterLoopAPID()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_rc(1500, 1500, 1500, 1000, 1000)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
