#!/usr/bin/env python3
import rclpy
from std_msgs.msg import Float64MultiArray

from magis_ros_controller.pluto_stabilizer import (HOLD, LAND, TAKEOFF, PlutoOuterLoopPID,
                                                   clamp)

AXES = ('x', 'y', 'z')


class PlutoOuterLoopAPID(PlutoOuterLoopPID):
    def __init__(self):
        super().__init__('pluto_outer_loop_apid')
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

        self.gains_pub = self.create_publisher(
            Float64MultiArray, f'/{self.drone_ns}/apid_gains', 10)
        self.get_logger().info(
            f'[{self.drone_ns}] APID outer loop ({self.law} law): gamma={self.gammas}, '
            f'gamma_delta={self.gamma_delta}, sigma={self.sigma}, range=+-{self.gain_range:.0%}')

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
        self.adapting = (self.mode == HOLD and self.vision_ok and self.curr_z > self.min_z)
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
        super().position_step()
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
        node.publish_rc(1500, 1500, 1500, 1000, 1000)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
