#!/usr/bin/env python3
import math
import threading
import time
from dataclasses import replace

import numpy as np
import rclpy
from geometry_msgs.msg import Transform, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Bool, Empty, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

from magis_ros_controller.planner import swarm_dynamic as sd
from magis_ros_controller.planner import swarm_line_sim as sls


class ClosedLoopExecutor(sd.Executor):
    lift_z = 0.05

    def step_measured(self, X, dt):
        if self.done:
            return None
        if self.leg is None and not self._next_leg():
            self.done = True
            self.log('info', 'Mission complete.')
            return None
        self.t += dt
        self.tau += dt
        P, V, A = self.leg.ref(self.tau)
        self.ref_now = P
        cfg = self.cfg
        self.x = np.array(X, float)
        self.x[:, 2] = np.maximum(self.x[:, 2], 0.0)
        air = self.x[:, 2] > self.lift_z
        self.d = np.where(air[:, None], self.x - P, 0.0)
        up = self.x[:, 2] > 0.05
        if up.any():
            D = sls.pair_dists(self.x)
            iu = np.triu_indices(len(self.x), 1)
            m = up[iu[0]] | up[iu[1]]
            if m.any():
                self.min_air_sep = min(self.min_air_sep, D[iu][m].min())
        if not self.leg.frozen:
            dn = np.linalg.norm(self.d, axis=1)
            i = int(dn.argmax())
            if dn[i] > cfg.drift_threshold:
                self._replan(i, dn[i])
                P, V, A = self.leg.ref(self.tau)
                return P, V, A
        if self.tau >= self.leg.T - 1e-9:
            self.history[-1][1] = self.t
            self.leg = None
        return P, V, A


class SwarmFormation(Node):

    def __init__(self):
        super().__init__('swarm_formation')
        defaults = {
            'drones': [''],
            'discover_s': 5.0,
            'formation': 'line', 'circle_radius': 0.0,
            'circle_join_nearest': False,
            'line_x': 0.0, 'line_y': 0.0, 'line_z': 0.9, 'line_dir': 'y', 'delta': 0.6,
            'wave': False, 'wave_amplitude': 0.25, 'wave_period': 4.0, 'wave_cycles': 3.0,
            'wave_wavelength': 0.0,
            'wave_revolutions': 1.0,
            'drone_diagonal': 0.232, 'e_track': 0.12, 'e_loc': 0.02,
            'arena_half_x': 0.0, 'arena_half_y': 0.0, 'arena_max_z': 1.5,
            'camera_height': 3.0, 'camera_hfov': 1.21126, 'image_aspect': 720.0 / 1280.0,
            'marker_margin': 0.08,
            'staging_height': 0.20,
            'drift_threshold': 0.12,
            'v_max': 0.3, 'a_max': 0.6, 'j_max': 4.0,
            'rate': 25.0, 'hold_s': 5.0, 'land': True,
            'start_timeout': 60.0,
            'geofence_margin': 0.15,
            'land_all_on_failsafe': True,
            'csv_file': '',
        }
        for k, v in defaults.items():
            if k == 'line_dir':
                self.declare_parameter(k, v, ParameterDescriptor(dynamic_typing=True))
            else:
                self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.names = [str(s).strip('/') for s in g('drones') if s] or self._discover(float(g('discover_s')))
        if not self.names:
            raise RuntimeError('No drones found (no /pluto_N/state_estimate topics). Is the swarm running?')
        n = len(self.names)
        ax, ay, az = float(g('arena_half_x')), float(g('arena_half_y')), float(g('arena_max_z'))
        z_top = float(g('line_z')) + (float(g('wave_amplitude')) if bool(g('wave')) else 0.0)
        dist = float(g('camera_height')) - z_top
        tan_h = math.tan(float(g('camera_hfov')) / 2.0)
        tan_v = tan_h * float(g('image_aspect'))
        R_phys = float(g('drone_diagonal')) / 2.0
        ax = ax or dist * tan_v - float(g('marker_margin')) + R_phys
        ay = ay or dist * tan_h - float(g('marker_margin')) + R_phys
        self.view = (dist * tan_v, dist * tan_h, z_top)
        self.cfg = replace(
            sd.DynConfig(), n_drones=n, seed=0,
            drone_diagonal=float(g('drone_diagonal')), e_track=float(g('e_track')),
            e_loc=float(g('e_loc')),
            arena_min=(-ax, -ay, 0.0), arena_max=(ax, ay, az),
            line_center=(float(g('line_x')), float(g('line_y')), float(g('line_z'))),
            formation=str(g('formation')),
            circle_radius=(float(g('circle_radius')) or None),
            wave=bool(g('wave')), wave_amplitude=float(g('wave_amplitude')),
            wave_period=float(g('wave_period')), wave_cycles=float(g('wave_cycles')),
            wave_wavelength=(float(g('wave_wavelength')) or None),
            wave_revolutions=float(g('wave_revolutions')), land=False,
            line_dir=self._line_dir(str(g('line_dir'))),
            delta=float(g('delta')), staging_height=float(g('staging_height')),
            drift_threshold=float(g('drift_threshold')), noise_std=0.0,
            dt=1.0 / float(g('rate')),
            v_max=float(g('v_max')), a_max=float(g('a_max')), j_max=float(g('j_max')),
            save_gif=False)
        self.rate, self.hold_s, self.land = float(g('rate')), float(g('hold_s')), bool(g('land'))
        self.start_timeout = float(g('start_timeout'))
        self.join_nearest = bool(g('circle_join_nearest'))
        self.geofence_margin = float(g('geofence_margin'))
        self.land_all_on_failsafe = bool(g('land_all_on_failsafe'))
        self._airborne_seen = set()
        self.arena_max_z = az
        self.csv_file = str(g('csv_file'))

        self.est = {ns: None for ns in self.names}
        self.gt = {ns: None for ns in self.names}
        self.vision = {ns: False for ns in self.names}
        self.mode = {ns: None for ns in self.names}
        self.ref_pub, self.land_pub = {}, {}
        for ns in self.names:
            self.create_subscription(Odometry, f'/{ns}/state_estimate',
                                     lambda m, k=ns: self._pos(self.est, k, m), 10)
            self.create_subscription(Odometry, f'/{ns}/ground_truth/odom',
                                     lambda m, k=ns: self._pos(self.gt, k, m), 10)
            self.create_subscription(Bool, f'/{ns}/state_estimate/vision_ok',
                                     lambda m, k=ns: self.vision.__setitem__(k, m.data), 10)
            self.create_subscription(String, f'/{ns}/flight_mode',
                                     lambda m, k=ns: self.mode.__setitem__(k, m.data), 10)
            self.ref_pub[ns] = self.create_publisher(
                MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref', 10)
            self.land_pub[ns] = self.create_publisher(Empty, f'/{ns}/land', 10)
        self.get_logger().info(
            f'{n} drones {self.names}; R_eff = {self.cfg.R_eff * 100:.1f} cm, '
            f'keep-out 2R_eff = {self.cfg.d_safe * 100:.1f} cm, CAPT spacing '
            f'{self.cfg.d_capt * 100:.1f} cm, {self.cfg.formation}, delta {self.cfg.delta * 100:.0f} cm, '
            f'wave {"on" if self.cfg.wave else "off"}; camera sees +-{self.view[0]:.2f} x '
            f'+-{self.view[1]:.2f} m at the highest point z={self.view[2]:.2f} m')
        self.finished = False
        threading.Thread(target=self._run_safe, daemon=True).start()

    def _run_safe(self):
        try:
            self._run()
        except Exception:
            import traceback
            self.get_logger().error('Planner thread crashed, landing all drones:\n' + traceback.format_exc())
            for ns in self.names:
                self.land_pub[ns].publish(Empty())
            self.finished = True

    def _discover(self, wait_s):
        import re
        pat = re.compile(r'^/(pluto_(\d+))/state_estimate$')
        found, t_end = set(), time.monotonic() + wait_s
        while time.monotonic() < t_end:
            found |= {m.group(1) for t, _ in self.get_topic_names_and_types() if (m := pat.match(t))}
            time.sleep(0.25)
        found = sorted(found, key=lambda s: int(s.split('_')[1]))
        self.get_logger().info(f'Discovered {len(found)} drones: {found}')
        return found

    @staticmethod
    def _line_dir(v):
        if v == 'x':
            return (1.0, 0.0, 0.0)
        if v in ('y', 'True', 'true'):
            return (0.0, 1.0, 0.0)
        a = math.radians(float(v))
        return (math.cos(a), math.sin(a), 0.0)

    @staticmethod
    def _pos(store, key, msg):
        p = msg.pose.pose.position
        store[key] = np.array([p.x, p.y, p.z])

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep_sim(self, seconds):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            time.sleep(0.005)

    def _publish(self, ns, p, v, a):
        msg = MultiDOFJointTrajectoryPoint()
        tf = Transform()
        tf.translation.x, tf.translation.y, tf.translation.z = (float(c) for c in p)
        tf.rotation.w = 1.0
        vel, acc = Twist(), Twist()
        vel.linear.x, vel.linear.y, vel.linear.z = (float(c) for c in v)
        acc.linear.x, acc.linear.y, acc.linear.z = (float(c) for c in a)
        msg.transforms, msg.velocities, msg.accelerations = [tf], [vel], [acc]
        self.ref_pub[ns].publish(msg)

    def _outside(self):
        if self.geofence_margin < 0:
            return None
        hx, hy = self.view[0] + self.geofence_margin, self.view[1] + self.geofence_margin
        for ns in self.names:
            p = self.est[ns]
            if p is not None and (abs(p[0]) > hx or abs(p[1]) > hy or p[2] > self.arena_max_z):
                return ns, p
        return None

    def _failsafe(self):
        if not self.land_all_on_failsafe:
            return None
        for ns in self.names:
            m = self.mode[ns]
            if m in ('TAKEOFF', 'HOLD'):
                self._airborne_seen.add(ns)
            elif ns in self._airborne_seen and m in ('LAND', 'LANDED'):
                return ns
        return None

    def _abort_checks(self):
        hit = self._outside()
        if hit:
            self._geofence_land(hit)
            return True
        ns = self._failsafe()
        if ns:
            self.get_logger().error(f'{ns} is landing on its own (failsafe): landing all drones')
            for n in self.names:
                self.land_pub[n].publish(Empty())
            self.finished = True
            return True
        return False

    def _geofence_land(self, hit):
        ns, p = hit
        self.get_logger().error(
            f'GEOFENCE: {ns} at ({p[0]:+.2f}, {p[1]:+.2f}, {p[2]:.2f}) is outside the camera view '
            f'(+-{self.view[0]:.2f} x +-{self.view[1]:.2f} m + {self.geofence_margin:.2f}): landing all drones')
        for n in self.names:
            self.land_pub[n].publish(Empty())
        self.finished = True

    def _measured(self):
        return np.array([self.est[ns] - [0.0, 0.0, self.z0[i]] for i, ns in enumerate(self.names)])

    def _run(self):
        log = self.get_logger()
        t0 = time.monotonic()
        while rclpy.ok():
            ready = all(self.est[ns] is not None and self.vision[ns]
                        and self.mode[ns] in ('WAIT_LOCK', 'LANDED') for ns in self.names)
            if ready:
                break
            if time.monotonic() - t0 > self.start_timeout:
                log.error(f'Drones not ready (need WhyCon lock + flight_mode WAIT_LOCK or LANDED, i.e. '
                          f'pluto_stabilizer auto_takeoff:=false): modes {self.mode}, '
                          f'vision {self.vision}')
                self.finished = True
                return
            time.sleep(0.2)
        self.sleep_sim(1.0)

        starts = np.array([self.est[ns] for ns in self.names])
        self.z0 = starts[:, 2].copy()
        starts[:, 2] = 0.0
        if self.cfg.formation == 'circle' and self.join_nearest:
            phase = sls.nearest_circle_phase(self.cfg, starts)
            self.cfg = replace(self.cfg, circle_phase=phase)
            log.info(f'Joining the circle at the nearest point: ring rotated {math.degrees(phase):+.0f} deg')
        try:
            ex = ClosedLoopExecutor(self.cfg, log=log.info, starts=starts)
        except (ValueError, RuntimeError, sls.SCPFailure) as exc:
            log.error(f'Planner refused the mission: {exc}')
            self.finished = True
            return

        rec = dict(t=[], phase=[], ref=[], est=[], gt=[])
        dt_nom = 1.0 / self.rate
        t_last = self.now()
        final = None
        while rclpy.ok():
            t_now = self.now()
            dt = min(max(t_now - t_last, 0.0), 2 * dt_nom)
            t_last = t_now
            if self._abort_checks():
                return
            out = ex.step_measured(self._measured(), dt)
            if out is None:
                break
            P, V, A = out
            final = P
            for i, ns in enumerate(self.names):
                self._publish(ns, P[i] + [0.0, 0.0, self.z0[i]], V[i], A[i])
            self._record(rec, ex.t, ex.leg.name if ex.leg is not None else '', P)
            while self.now() - t_now < dt_nom and rclpy.ok():
                time.sleep(0.002)

        goals = final if final is not None else ex.ref_now
        log.info(f'Holding the {self.cfg.formation} for {self.hold_s:.0f} s')
        t_end, t = self.now() + self.hold_s, ex.t
        zero = np.zeros(3)
        while rclpy.ok() and self.now() < t_end:
            if self._abort_checks():
                return
            for i, ns in enumerate(self.names):
                self._publish(ns, goals[i] + [0.0, 0.0, self.z0[i]], zero, zero)
            t += dt_nom
            self._record(rec, t, 'HOLD', goals)
            self.sleep_sim(dt_nom)

        self._report(ex, rec, goals)
        if self.land:
            log.info('Landing')
            for ns in self.names:
                self.land_pub[ns].publish(Empty())
        self.finished = True

    def _record(self, rec, t, phase, P):
        rec['t'].append(t)
        rec['phase'].append(phase)
        rec['ref'].append(np.array(P, float))
        rec['est'].append(self._measured())
        rec['gt'].append([(self.gt[ns] - [0.0, 0.0, self.z0[i]]) if self.gt[ns] is not None
                          else (np.nan,) * 3 for i, ns in enumerate(self.names)])

    def _report(self, ex, rec, goals):
        log = self.get_logger().info
        names, N = self.names, len(self.names)
        T = np.array(rec['t'])
        R, E, G = (np.array(rec[k], float) for k in ('ref', 'est', 'gt'))
        have_gt = np.isfinite(G).all()
        A_ = G if have_gt else E
        src = 'ground truth' if have_gt else 'EKF (no ground truth)'
        dev = np.linalg.norm(A_ - R, axis=2)
        flying = (R[:, :, 2] > 0.05) | (A_[:, :, 2] > 0.05)
        log('================ SWARM FORMATION REPORT ================')
        log(f'Case: {ex.info["case"]}; {ex.t:.1f} s; re-plans {ex.stats["drift_replans"]}, '
            f'CAPT violations {ex.stats["capt_violations"]}, SCP solves {ex.stats["scp_solves"]}')
        log(f'Deviation from the planned path ({src} vs reference, while flying), cm:')
        for i, nm in enumerate(names):
            f = flying[:, i]
            if not f.any():
                log(f'  {nm}: never flew')
                continue
            d = dev[f, i]
            est_err = (np.linalg.norm(E[f, i] - G[f, i], axis=1).max() * 100) if have_gt else math.nan
            log(f'  {nm}: mean {d.mean() * 100:5.1f}  max {d.max() * 100:5.1f}   '
                f'EKF error max {est_err:4.1f}')
        wave = np.array([str(p).startswith('WAVE') for p in rec['phase']])
        if wave.any():
            dz = (A_[wave, :, 2] - R[wave, :, 2]) * 100
            amp = (R[wave, :, 2].max(0) - R[wave, :, 2].min(0)) / 2 * 100
            log('Sine wave tracking (z, actual - reference), cm: ' + ', '.join(
                f'{nm} rms {np.sqrt(np.mean(dz[:, i] ** 2)):.1f} max {np.abs(dz[:, i]).max():.1f} '
                f'(ref amplitude {amp[i]:.0f})' for i, nm in enumerate(names)))
        if N > 1:
            iu = np.triu_indices(N, 1)
            D = np.linalg.norm(A_[:, :, None, :] - A_[:, None, :, :], axis=3)[:, iu[0], iu[1]]
            air = flying[:, iu[0]] | flying[:, iu[1]]
            Dm = np.where(air, D, np.inf)
            if np.isfinite(Dm).any():
                k, q = np.unravel_index(np.argmin(Dm), Dm.shape)
                log(f'Closest approach: {Dm[k, q] * 100:.1f} cm ({names[iu[0][q]]}-{names[iu[1][q]]} '
                    f'at t={T[k]:.1f}s, {rec["phase"][k]}); body contact ~{16.4:.1f} cm, '
                    f'planner keep-out {self.cfg.d_safe * 100:.1f} cm')
        log(f'Final distance from {self.cfg.formation} slot (not an error message), cm: ' + ', '.join(
            f'{nm} {np.linalg.norm(A_[-1, i] - goals[i]) * 100:.1f}' for i, nm in enumerate(names)))
        if self.csv_file:
            with open(self.csv_file, 'w') as fh:
                cols = ['t', 'phase'] + [f'{nm}_{a}_{c}' for nm in names
                                         for a in ('ref', 'gt', 'est') for c in 'xyz']
                fh.write(','.join(cols) + '\n')
                for r in range(len(T)):
                    row = [f'{T[r]:.3f}', rec['phase'][r].replace(',', ';')]
                    for i in range(N):
                        row += [f'{v:.4f}' for v in (*R[r, i], *G[r, i], *E[r, i])]
                    fh.write(','.join(row) + '\n')
            log(f'Saved {self.csv_file}')


def main(args=None):
    rclpy.init(args=args)
    node = SwarmFormation()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
