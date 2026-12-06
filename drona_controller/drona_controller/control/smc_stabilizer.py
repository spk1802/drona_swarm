#!/usr/bin/env python3

import rclpy
from std_msgs.msg import Float64MultiArray

from drona_controller.control.pluto_stabilizer import HOLD, LAND, TAKEOFF, PlutoOuterLoopPID, clamp
from drona_controller.control.smc_law import AxisGains, SMCConfig, SMCLaw
from drona_controller.firmware import magis_model as mm

SMC_PARAMS = {
    'smc_xy_k': 1.0, 'smc_xy_K': 0.10, 'smc_xy_Phi': 0.08, 'smc_xy_tau': 0.30,
    'smc_xy_ki': 0.3, 'smc_xy_imax': 0.15,
    'smc_z_k': 2.0, 'smc_z_K': 0.05, 'smc_z_Phi': 0.10, 'smc_z_tau': 0.20,
    'smc_z_ki': 0.2, 'smc_z_imax': 0.15,
    'smc_z_notch_wn': 7.6, 'smc_z_notch_zeta': 0.12, 'smc_z_notch_damp': 0.7,
    'smc_k_v': 4.0,
    'smc_v_max_xy': 1.0,
    'smc_max_tilt_deg': 15.0,
    'ground_xy_hold_z': 0.10,
    'liftoff_climb': 0.0,
    'liftoff_ramp': 0.0,
    'liftoff_climb_max': 0.0,
    'liftoff_vz_detect': 0.0,
    'liftoff_backoff': 0.0,
    'takeoff_max_climb': 0.0,
    'takeoff_cap_tol': 0.15,
    'trim_start_up': 0.10,
    'trim_ramp_s': 1.0,
}


class SMCStabilizer(PlutoOuterLoopPID):
    def __init__(self):
        super().__init__()
        for k, v in SMC_PARAMS.items():
            self.declare_parameter(k, v)
        g = lambda k: float(self.get_parameter(k).value)  # noqa: E731
        self.ground_xy_hold_z = g('ground_xy_hold_z')
        self.liftoff_climb = g('liftoff_climb')
        self.liftoff_ramp = g('liftoff_ramp')
        self.liftoff_climb_max = max(g('liftoff_climb_max'), self.liftoff_climb)
        self._liftoff_req = self.liftoff_climb
        self.liftoff_vz_detect = g('liftoff_vz_detect')
        self.liftoff_backoff = g('liftoff_backoff')
        self._rising, self._sunk_since = False, None
        self.trim_start_up = g('trim_start_up')
        self.trim_ramp_s = g('trim_ramp_s')
        self.takeoff_max_climb = g('takeoff_max_climb')
        self.takeoff_cap_tol = g('takeoff_cap_tol')
        self.cap_release_z = self.target_z
        self._climb_capped = False
        self.law = SMCLaw(SMCConfig(
            xy=AxisGains(g('smc_xy_k'), g('smc_xy_K'), g('smc_xy_Phi'), g('smc_xy_tau'),
                         g('smc_xy_ki'), g('smc_xy_imax')),
            z=AxisGains(g('smc_z_k'), g('smc_z_K'), g('smc_z_Phi'), g('smc_z_tau'),
                        g('smc_z_ki'), g('smc_z_imax')),
            k_v=g('smc_k_v'), v_max_xy=g('smc_v_max_xy'), max_tilt_deg=g('smc_max_tilt_deg'),
            max_climb=g('max_climb'), max_descent=g('max_descent'),
            z_notch_wn=g('smc_z_notch_wn'), z_notch_zeta=g('smc_z_notch_zeta'),
            z_notch_damp=g('smc_z_notch_damp'), dt=self.dt))
        self.max_climb_full = self.law.cfg.max_climb
        self._law_mode = None
        self.smc_pub = self.create_publisher(Float64MultiArray, f'/{self.drone_ns}/smc_debug', 10)
        if self.throttle_mode != 'climb_rate':
            raise ValueError('smc_stabilizer needs throttle_mode climb_rate (MagisV2 ALT_HOLD)')
        self.get_logger().info(f'[{self.drone_ns}] SMC outer loop (k_v {self.law.cfg.k_v}, '
                               f'z k {self.law.cfg.z.k} tau {self.law.cfg.z.tau}, '
                               f'notch {self.law.cfg.z_notch_wn} rad/s, '
                               f'xy tau {self.law.cfg.xy.tau})')

    def liftoff_request(self):
        if self.climb_start is None or self.liftoff_ramp <= 0.0:
            return self.liftoff_climb
        now = self.now()
        up = self.curr_z - self.ground_z
        if self.liftoff_vz_detect > 0.0:
            rising = self.vz >= self.liftoff_vz_detect or up >= self.liftoff_height
        else:
            rising = up >= 0.5 * self.liftoff_height
        if rising:
            if not self._rising and self.liftoff_backoff > 0.0:
                self.get_logger().info(
                    f'[{self.drone_ns}] leaving the floor (up {up * 100:+.1f} cm, vz {self.vz:+.2f} m/s): climb '
                    f'request {self._liftoff_req:.2f} -> {self._backed_off():.2f} m/s')
            self._rising, self._sunk_since = True, None
        elif self._rising and up < 0.01:
            if self._sunk_since is None:
                self._sunk_since = now
            elif now - self._sunk_since > 0.3:
                self._rising, self._sunk_since = False, None
                self.climb_start = now - (self._liftoff_req - self.liftoff_climb) / self.liftoff_ramp
        if not self._rising:
            want = self.liftoff_climb + self.liftoff_ramp * (now - self.climb_start)
            self._liftoff_req = min(self.liftoff_climb_max, max(self._liftoff_req, want))
            return self._liftoff_req
        return self._backed_off()

    def trim_start(self):
        up = self.height_up()
        return up > 0.10 or (self._rising and up >= self.trim_start_up)

    def _backed_off(self):
        return max(self.liftoff_climb, self._liftoff_req - self.liftoff_backoff)

    def climb_cap(self):
        if self._climb_capped and self.mode == HOLD and self.curr_z >= self.cap_release_z - self.takeoff_cap_tol:
            self._climb_capped = False
            self.get_logger().info(f'[{self.drone_ns}] at {self.curr_z:.2f} m: take-off climb cap '
                                   f'{self.takeoff_max_climb:g} m/s off, max_climb {self.max_climb_full:g} m/s')
        cap = min(self.takeoff_max_climb, self.max_climb_full) if self._climb_capped else self.max_climb_full
        self.law.cfg.max_climb = cap
        return cap

    def on_mode_change(self, mode):
        if mode == TAKEOFF:
            self._liftoff_req = self.liftoff_climb
            self._rising, self._sunk_since = False, None
            self._climb_capped = self.takeoff_max_climb > 0.0
        super().on_mode_change(mode)

    def position_step(self):
        if self.mode != self._law_mode:
            if self.mode != LAND:
                self.law.reset()
            self._law_mode = self.mode
        ff = self.ff_fresh()
        rv = self.ref_vel if ff else (0.0, 0.0, 0.0)
        if self.mode == LAND:
            rv = (0.0, 0.0, self.land_vz_ff)
        ra = self.ref_acc if (ff and self.use_ff_accel) else (0.0, 0.0, 0.0)
        lifting = self.mode == TAKEOFF and self.liftoff_climb > 0.0 and not self.lifted
        integrate = (self.height_up() > 0.15 and self.vision_ok and self.mode in (HOLD, TAKEOFF)
                     and not lifting)
        on_ground = (self.mode in (TAKEOFF, LAND)
                     and self.curr_z < self.ground_z + self.ground_xy_hold_z)
        on_ground = on_ground or (self.mode == LAND and self._land_touched)
        self.climb_cap()
        pitch, roll, vz_cmd, dbg = self.law.step(
            self.dt, (self.curr_x, self.curr_y, self.curr_z), (self.vx, self.vy, self.vz), self.yaw,
            (self.target_x, self.target_y, self.setpoint_z), rv, ra, integrate=integrate)
        if on_ground:
            pitch = roll = 0.0
        if lifting:
            vz_cmd = self.liftoff_request()
        thr = clamp(mm.climb_cms_to_throttle(vz_cmd * 100.0), self.throttle_min, self.throttle_max)
        trim_roll, trim_pitch = self.trim_offsets(self.now())
        rc_yaw = self.yaw_stick(self.max_yaw_rc) if self.height_up() > 0.1 else 1500.0
        self.publish_rc(mm.angle_deg_to_stick(roll) + trim_roll, mm.angle_deg_to_stick(pitch) + trim_pitch,
                        rc_yaw, thr, 1500)
        self.smc_pub.publish(Float64MultiArray(data=[
            *dbg, self.law.ix, self.law.iy, self.law.iz, pitch, roll, float(thr)]))


def main(args=None):
    rclpy.init(args=args)
    node = SMCStabilizer()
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
