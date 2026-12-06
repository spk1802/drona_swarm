#!/usr/bin/env python3
import math
import statistics
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Transform, Twist, Vector3Stamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node

from drona_controller.tools.events import EventPub
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

from drona_controller.formation import vf_cbf as vc


def floor_attitude(samples):
    if not samples:
        return math.nan, math.nan
    return (statistics.median(s[0] for s in samples), statistics.median(s[1] for s in samples))


def level_ok(roll, pitch, max_deg):
    if max_deg <= 0.0 or math.isnan(roll) or math.isnan(pitch):
        return True
    return math.hypot(roll, pitch) <= max_deg


def tilt_message(ns, roll, pitch, max_deg):
    return (f'{ns} is NOT LEVEL on the floor: FC reads roll {roll:+.1f} pitch {pitch:+.1f} deg '
            f'(tilt {math.hypot(roll, pitch):.1f} > {max_deg:g} deg). Its position estimate drifts and the '
            f'take-off aborts as a "slide". Set it flat (legs, marker, nothing under it); if it IS flat, '
            f'power-cycle it on flat ground or re-level its accelerometer. Waiting, nobody takes off')


class VFCBFFormation(Node):

    def __init__(self):
        super().__init__('vf_cbf_formation')
        defaults = {
            'drones': [''], 'discover_s': 5.0,
            'formation': 'line', 'circle_radius': 0.0,
            'line_x': 0.0, 'line_y': 0.0, 'line_z': 0.9, 'line_dir': 'y', 'delta': 0.6,
            'slot_order': [''],
            'lift_z': 0.35, 'V_c': 0.25, 'k_e': 4.0, 'k_s': 1.0, 'V_t': 0.25, 'k_phi': 1.0, 'k_z': 1.5,
            'V_z': 0.3, 'v_tot': 1.0, 'circle_field': 'atan', 'k_sigma': 0.0,
            'a_max_ref': 0.6,
            'lift_through': True,
            'cbf_box': True,
            'drone_diagonal': 0.232, 'cbf_margin': 0.12, 'cbf_gamma': 3.0, 'cbf_gamma_box': 2.0,
            'v_max': 1.0,
            'v_max_z': 0.3,
            'cbf_order': 1,
            'camera_height': 3.0, 'camera_hfov': 1.21126, 'image_aspect': 720.0 / 1280.0,
            'marker_margin': 0.08, 'arena_max_z': 1.5,
            'arena_half_x': 0.0, 'arena_half_y': 0.0, 'arena_margin': 0.25,
            'carrot_reset': 0.15, 'carrot_a_tau': 0.15, 'airborne_z': 0.10,
            'takeoff_lead': 0.10,
            'form_tol_xy': 0.05, 'form_tol_z': 0.05, 'form_hold_s': 1.0, 'assemble_timeout': 45.0,
            'rate': 50.0, 'hold_s': 5.0, 'land': True, 'start_timeout': 60.0,
            'require_link': False, 'link_timeout': 1.0,
            'level_max_deg': 6.0, 'level_window': 25,
            'report_file': '',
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
        z0 = float(g('line_z'))
        dist = float(g('camera_height')) - z0
        tan_h = math.tan(float(g('camera_hfov')) / 2.0)
        view = (dist * tan_h * float(g('image_aspect')), dist * tan_h)
        box = [view[0] - float(g('marker_margin')), view[1] - float(g('marker_margin'))]
        for i, k in enumerate(('arena_half_x', 'arena_half_y')):
            if float(g(k)) > 0.0:
                box[i] = min(box[i], float(g(k)) - float(g('arena_margin')))
        box = tuple(box)
        ld = self._line_dir(str(g('line_dir')))
        order = [str(s).strip('/') for s in g('slot_order') if s]
        if order and sorted(order) != sorted(self.names):
            raise RuntimeError(f'slot_order {order} must list exactly the drones {self.names}')
        line_order = tuple(order.index(ns) for ns in self.names) if order else ()
        r = float(g('circle_radius'))
        self.vf = vc.VFConfig(
            formation=str(g('formation')), center=(float(g('line_x')), float(g('line_y'))), z0=z0,
            line_dir=ld, delta=float(g('delta')), radius=(r if r > 0 else None), lift_z=float(g('lift_z')),
            V_c=float(g('V_c')), k_e=float(g('k_e')), k_s=float(g('k_s')), V_t=float(g('V_t')),
            k_phi=float(g('k_phi')), k_z=float(g('k_z')), V_z=float(g('V_z')), v_tot=float(g('v_tot')),
            circle_field=str(g('circle_field')), k_sigma=float(g('k_sigma')), a_max=float(g('a_max_ref')),
            lift_through=bool(g('lift_through')), line_order=line_order)
        R_phys = float(g('drone_diagonal')) / 2.0
        self.cbf = vc.CBFConfig(
            R_phys=R_phys, margin=float(g('cbf_margin')), gamma=float(g('cbf_gamma')),
            gamma_box=float(g('cbf_gamma_box')), v_max=float(g('v_max')),
            v_max_z=float(g('v_max_z')), box=box,
            z_max=float(g('arena_max_z')) - R_phys, cbf_order=int(g('cbf_order')), box_on=bool(g('cbf_box')))
        if not self.cbf.box_on:
            self.get_logger().warn('cbf_box false: the CBF does NOT keep the drones inside the arena box')
        goals = vc.slot_positions(self.vf, np.arange(n) if self.vf.formation == 'circle'
                                  else (np.arange(n) - (n - 1) / 2.0) * self.vf.delta, n)
        gap = min(np.linalg.norm(goals[i] - goals[j]) for i in range(n) for j in range(i + 1, n)) if n > 1 else 9
        if gap < self.cbf.d_s + 0.01:
            raise RuntimeError(f'slot spacing {gap:.3f} m < CBF keep-out d_s {self.cbf.d_s:.3f} m: '
                               f'raise delta or lower cbf_margin')
        if np.any(np.abs(goals[:, 0]) > box[0]) or np.any(np.abs(goals[:, 1]) > box[1]):
            raise RuntimeError(f'the {self.vf.formation} does not fit the camera box +-{box[0]:.2f} x '
                               f'+-{box[1]:.2f} m: lower delta / N')
        p = {k: g(k) for k in ('rate', 'hold_s', 'land', 'start_timeout', 'report_file',
                               'form_tol_xy', 'form_tol_z', 'form_hold_s', 'assemble_timeout',
                               'carrot_reset', 'carrot_a_tau', 'airborne_z', 'takeoff_lead')}
        self.p = p
        self.est = {ns: None for ns in self.names}
        self.vel = {ns: np.zeros(3) for ns in self.names}
        self.gt = {ns: None for ns in self.names}
        self.vision = {ns: False for ns in self.names}
        self.mode = {ns: None for ns in self.names}
        self.link_t = {ns: None for ns in self.names}
        self.level_max = float(self.get_parameter('level_max_deg').value)
        self.att = {ns: deque(maxlen=max(1, int(self.get_parameter('level_window').value))) for ns in self.names}
        self.failed = False
        self.ref_pub, self.land_pub = {}, {}
        for ns in self.names:
            self.create_subscription(Odometry, f'/{ns}/state_estimate', lambda m, k=ns: self._odom(k, m), 10)
            self.create_subscription(Vector3Stamped, f'/{ns}/magis_attitude_deg',
                                     lambda m, k=ns: self._attitude(k, m), 10)
            self.create_subscription(Odometry, f'/{ns}/ground_truth/odom',
                                     lambda m, k=ns: self.gt.__setitem__(k, self._xyz(m)), 10)
            self.create_subscription(Bool, f'/{ns}/state_estimate/vision_ok',
                                     lambda m, k=ns: self.vision.__setitem__(k, m.data), 10)
            self.create_subscription(String, f'/{ns}/flight_mode',
                                     lambda m, k=ns: self.mode.__setitem__(k, m.data), 10)
            self.ref_pub[ns] = self.create_publisher(MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref', 10)
            self.land_pub[ns] = self.create_publisher(Empty, f'/{ns}/land', 10)
        self.status_pub = self.create_publisher(Float64MultiArray, '/vf_cbf_formation/status', 10)
        self.events = EventPub(self, '/vf_cbf_formation/events')
        self.get_logger().info(
            f'{n} drones {self.names}: VF + CBF {self.vf.formation}, delta {self.vf.delta:.2f} m, '
            f'd_s {self.cbf.d_s * 100:.1f} cm, gamma {self.cbf.gamma}/s, camera box +-{box[0]:.2f} x '
            f'+-{box[1]:.2f} m, {p["rate"]:.0f} Hz')
        self.finished = False
        threading.Thread(target=self._run, daemon=True).start()

    def _discover(self, wait_s):
        import re
        pat = re.compile(r'^/(pluto_(\d+))/state_estimate$')
        found, t_end = set(), time.monotonic() + wait_s
        while time.monotonic() < t_end:
            found |= {m.group(1) for t, _ in self.get_topic_names_and_types() if (m := pat.match(t))}
            time.sleep(0.25)
        return sorted(found, key=lambda s: int(s.split('_')[1]))

    @staticmethod
    def _line_dir(v):
        if v == 'x':
            return (1.0, 0.0)
        if v == 'y':
            return (0.0, 1.0)
        a = math.radians(float(v))
        return (math.cos(a), math.sin(a))

    @staticmethod
    def _xyz(msg):
        q = msg.pose.pose.position
        return np.array([q.x, q.y, q.z])

    def _odom(self, k, msg):
        self.est[k] = self._xyz(msg)
        v = msg.twist.twist.linear
        self.vel[k] = np.array([v.x, v.y, v.z])

    def _attitude(self, k, msg):
        self.link_t[k] = time.monotonic()
        self.att[k].append((msg.vector.x, msg.vector.y))

    def _level(self, ns):
        roll, pitch = floor_attitude(self.att[ns])
        return level_ok(roll, pitch, self.level_max), roll, pitch

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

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

    def _measured(self):
        return np.array([self.est[ns] - [0.0, 0.0, self.z0[i]] for i, ns in enumerate(self.names)])

    def _gt(self):
        return np.array([(self.gt[ns] - [0.0, 0.0, self.z0[i]]) if self.gt[ns] is not None else (np.nan,) * 3
                         for i, ns in enumerate(self.names)])

    def _run(self):
        log = self.get_logger()
        t0 = t_log = time.monotonic()
        need_link = bool(self.get_parameter('require_link').value)
        link_to = float(self.get_parameter('link_timeout').value)
        link_ok = lambda ns: (not need_link) or (  # noqa: E731
            self.link_t[ns] is not None and time.monotonic() - self.link_t[ns] < link_to)
        tilted_seen = set()
        while rclpy.ok():
            if all(self.est[ns] is not None and self.vision[ns] and self.mode[ns] in ('WAIT_LOCK', 'LANDED')
                   and link_ok(ns) and self._level(ns)[0] for ns in self.names):
                break
            for ns in self.names:
                ok, r, pt = self._level(ns)
                if not ok and ns not in tilted_seen:
                    tilted_seen.add(ns)
                    log.error(tilt_message(ns, r, pt, self.level_max))
                    self.events('not_level', f'{ns} roll {r:+.1f} pitch {pt:+.1f} deg on the floor')
                elif ok and ns in tilted_seen:
                    tilted_seen.discard(ns)
                    log.info(f'{ns}: level now (roll {r:+.1f}, pitch {pt:+.1f} deg)')
                    self.events('level', f'{ns} roll {r:+.1f} pitch {pt:+.1f} deg')
            if time.monotonic() - t_log > 5.0:
                t_log = time.monotonic()
                for ns in self.names:
                    lvl, r, pt = self._level(ns)
                    miss = [w for w, ok in (('drone link (no MSP telemetry)', link_ok(ns)),
                                            ('WhyCon lock', self.vision[ns]),
                                            ('estimate', self.est[ns] is not None),
                                            ('flight_mode WAIT_LOCK', self.mode[ns] in ('WAIT_LOCK', 'LANDED')),
                                            (f'level (FC reads roll {r:+.1f} pitch {pt:+.1f} deg, max '
                                             f'{self.level_max:g})', lvl))
                            if not ok]
                    if miss:
                        log.warn(f'{ns}: waiting for ' + ', '.join(miss) + ' before take-off')
            if time.monotonic() - t0 > self.p['start_timeout']:
                tilted = {ns: '%+.1f/%+.1f' % self._level(ns)[1:] for ns in self.names if not self._level(ns)[0]}
                log.error(f'Drones not ready after {self.p["start_timeout"]:.0f} s, NOT taking off '
                          f'(need drone link, WhyCon lock, flight_mode WAIT_LOCK, level): modes {self.mode}, '
                          f'vision {self.vision}' + (f', not level (roll/pitch deg) {tilted}' if tilted else ''))
                self.failed = True
                self.finished = True
                return
            time.sleep(0.2)
        end = self.now() + 1.0
        while rclpy.ok() and self.now() < end:
            time.sleep(0.005)
        self.z0 = np.array([self.est[ns][2] for ns in self.names])
        n = len(self.names)
        dt_nom = 1.0 / float(self.p['rate'])
        asm = vc.VFCBFAssembly(n, self.vf, self.cbf, dt_nom)
        P0 = self._measured()
        P0[:, 2] = 0.0
        carrot = vc.Carrot(P0, dt_nom, a_tau=float(self.p['carrot_a_tau']), reset_dist=float(self.p['carrot_reset']))
        rec = dict(t=[], t_sim=[], phase=[], ref=[], est=[], gt=[])
        t_start = t_last = self.now()
        phase, t_ok, t_formed, t_hold_end = 'LIFT', None, None, None
        log.info('VF + CBF assembly started')
        self.events('start', f'VF + CBF {self.vf.formation}, {n} drones')
        seen = {'resets': 0, 'infeasible': 0, 'deadlocks': 0, 'active': 0}
        while rclpy.ok():
            t_now = self.now()
            dt = min(max(t_now - t_last, 1e-3), 3 * dt_nom)
            t_last = t_now
            t = t_now - t_start
            Pm = self._measured()
            Vm = np.array([self.vel[ns] for ns in self.names])
            v_safe = asm.step(Pm, Vm if self.cbf.cbf_order == 2 else None, P_field=carrot.p, dt=dt)
            air = Pm[:, 2] > float(self.p['airborne_z'])
            pr, vr, ar = carrot.step(v_safe, Pm, dt=dt, can_reset=air)
            lead = float(self.p['takeoff_lead'])
            if lead > 0.0:
                for i, ns in enumerate(self.names):
                    if self.mode[ns] == 'TAKEOFF' and carrot.p[i, 2] > Pm[i, 2] + lead:
                        carrot.p[i, 2] = Pm[i, 2] + lead
                        pr[i, 2] = carrot.p[i, 2]
            for i, ns in enumerate(self.names):
                self._publish(ns, pr[i] + [0.0, 0.0, self.z0[i]], vr[i], ar[i])
            if phase == 'LIFT' and asm.stage == 'B':
                phase = 'ASSEMBLE'
                self.events('phase', f'LIFT -> ASSEMBLE at t={t:.1f}s')
                log.info(f'Lift done at t={t:.1f}s, slots ' + ', '.join(
                    f'{ns} ({g[0]:+.2f}, {g[1]:+.2f})' for ns, g in zip(self.names, asm.goals()[:, :2]))
                    + (' (slot_order)' if self.vf.line_order else ' (current order along the line)'
                       if self.vf.formation == 'line' else ' (shortest total distance)'))
            if phase == 'ASSEMBLE':
                err = Pm - asm.goals()
                ok = (np.linalg.norm(err[:, :2], axis=1).max() <= self.p['form_tol_xy']
                      and np.abs(err[:, 2]).max() <= self.p['form_tol_z'])
                t_ok = (t_ok if t_ok is not None else t) if ok else None
                timeout = t > float(self.p['assemble_timeout'])
                if (t_ok is not None and t - t_ok >= self.p['form_hold_s']) or timeout:
                    t_formed = t_ok if not timeout else None
                    phase, t_hold_end = 'HOLD', t + float(self.p['hold_s'])
                    self.events('phase', f'ASSEMBLE -> HOLD at t={t:.1f}s' + (' (timeout)' if timeout else ' (formed)'))
                    if timeout:
                        log.error(f'Formation not reached in {self.p["assemble_timeout"]:.0f} s '
                                  f'(worst error {np.linalg.norm(err, axis=1).max() * 100:.1f} cm); holding anyway')
                    else:
                        log.info(f'{self.vf.formation.capitalize()} formed at t={t_formed:.1f}s; '
                                 f'holding {self.p["hold_s"]:.1f} s')
            d = np.linalg.norm(Pm[:, None, :2] - Pm[None, :, :2], axis=2) if n > 1 else np.full((1, 1), np.inf)
            np.fill_diagonal(d, np.inf)
            dmin = float(d.min()) if n > 1 else -1.0
            now_c = {'resets': carrot.resets, 'infeasible': asm.stats.infeasible, 'deadlocks': asm.stats.deadlocks,
                     'active': int(asm.n_active > 0)}
            for k, ev in (('resets', 'carrot_reset'), ('infeasible', 'qp_infeasible'), ('deadlocks', 'deadlock')):
                if now_c[k] > seen[k]:
                    self.events(ev, f'total {now_c[k]} at t={t:.1f}s')
            if now_c['active'] != seen['active']:
                self.events('cbf_engaged' if now_c['active'] else 'cbf_released',
                            f'{asm.n_active} pair(s), min distance {dmin:.2f} m at t={t:.1f}s')
            seen = now_c
            self.status_pub.publish(Float64MultiArray(data=[
                {'LIFT': 0.0, 'ASSEMBLE': 1.0, 'HOLD': 2.0}[phase], t, float(asm.n_active), dmin,
                asm.stats.qp_times[-1] * 1e3 if asm.stats.qp_times else float('nan'), float(carrot.resets),
                float(asm.stats.infeasible), float(asm.stats.deadlocks), float(asm.perturb.sum())]))
            rec['t'].append(t)
            rec['t_sim'].append(t_now)
            rec['phase'].append(phase)
            rec['ref'].append(pr)
            rec['est'].append(Pm)
            rec['gt'].append(self._gt())
            if phase == 'HOLD' and t >= t_hold_end:
                break
            while rclpy.ok() and self.now() - t_now < dt_nom:
                time.sleep(0.001)
        self._report(asm, carrot, rec, t_formed)
        self.events('done', 'assembly finished' + (', landing' if self.p['land'] else ', hand-over to the wave'))
        if self.p['land']:
            log.info('Landing')
            for ns in self.names:
                self.land_pub[ns].publish(Empty())
        self.finished = True

    def _report(self, asm, carrot, rec, t_formed):
        lines = []
        names, N = self.names, len(self.names)
        T = np.array(rec['t'])
        R, E, G = (np.array(rec[k], float) for k in ('ref', 'est', 'gt'))
        have_gt = np.isfinite(G).all()
        A_ = G if have_gt else E
        src = 'ground truth' if have_gt else 'EKF (no ground truth)'
        qp = np.array(asm.stats.qp_times) * 1e3
        lines.append('================ VF + CBF FORMATION REPORT ================')
        lines.append(f'{self.vf.formation}, N={N}, d_s {self.cbf.d_s * 100:.1f} cm, gamma {self.cbf.gamma}/s; '
                     f'formed (estimate within {self.p["form_tol_xy"] * 100:.0f}/{self.p["form_tol_z"] * 100:.0f} cm) '
                     + (f'at t={t_formed:.1f}s' if t_formed is not None else 'NOT within the timeout'))
        lines.append(f'QP: {len(qp)} ticks, median {np.median(qp):.2f} ms, p99 {np.percentile(qp, 99):.2f} ms, '
                     f'max {qp.max():.2f} ms; infeasible ticks {asm.stats.infeasible}; deadlocks '
                     f'{asm.stats.deadlocks}; carrot resets {carrot.resets}')
        flying = A_[:, :, 2] > 0.05
        dev = np.linalg.norm(A_ - R, axis=2)
        lines.append(f'Deviation from the reference ({src}, while flying), cm:')
        for i, nm in enumerate(names):
            d = dev[flying[:, i], i]
            if len(d):
                lines.append(f'  {nm}: mean {d.mean() * 100:5.1f}  max {d.max() * 100:5.1f}')
        if N > 1:
            iu = np.triu_indices(N, 1)
            D = np.linalg.norm(A_[:, iu[0]] - A_[:, iu[1]], axis=2)
            Dm = np.where(flying[:, iu[0]] | flying[:, iu[1]], D, np.inf)
            if np.isfinite(Dm).any():
                k, q = np.unravel_index(np.argmin(Dm), Dm.shape)
                lines.append(f'Closest approach: {Dm[k, q] * 100:.1f} cm ({names[iu[0][q]]}-{names[iu[1][q]]} at '
                             f't={T[k]:.1f}s, {rec["phase"][k]}); contact {2 * self.cbf.R_phys * 100:.1f} cm, '
                             f'keep-out {self.cbf.d_s * 100:.1f} cm')
        goals = asm.goals()
        if goals is not None:
            lines.append('Final distance from slot, cm: ' + ', '.join(
                f'{nm} {np.linalg.norm(A_[-1, i] - goals[i]) * 100:.1f}' for i, nm in enumerate(names)))
        for ln in lines:
            self.get_logger().info(ln)
        if self.p['report_file']:
            with open(self.p['report_file'], 'w') as fh:
                fh.write('\n'.join(lines) + '\n')


def main(args=None):
    rclpy.init(args=args)
    node = VFCBFFormation()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.02)
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        failed = node.failed
        node.destroy_node()
        rclpy.try_shutdown()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
