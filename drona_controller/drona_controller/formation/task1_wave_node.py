#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Transform, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, Float64MultiArray, String

from drona_controller.tools.events import EventPub
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

from drona_controller.formation.wave_leader import (WaveLeader, WaveParams, assign_slots,
                                                        camera_view, circle_radius, circle_slots,
                                                        line_slots, separation_guard, stretch_period,
                                                        validate)


class WaveTask(Node):
    def __init__(self, formation='line', name='task1_wave'):
        super().__init__(name)
        defaults = {
            'drones': [''],
            'formation': formation,
            'line_x': 0.0, 'line_y': 0.0, 'line_z': 0.9,
            'line_dir': 90.0,
            'delta': 0.6,
            'circle_radius': 0.0, 'circle_period': 30.0, 'k_wave': 1, 'ccw': True,
            'camera_height': 3.0, 'camera_hfov': 1.21126, 'image_aspect': 720.0 / 1280.0,
            'marker_margin': 0.08,
            'wave_amplitude': 0.25, 'wave_period': 6.2, 'wave_cycles': 3.0,
            'phase_step_deg': 90.0, 'ramp_time': 2.0, 'k_sigma': 2.0,
            'clock': 'leader', 'sync_a': 2.0, 'sync_b': 2.5, 'sync_d': 1.2, 'sync_rate_min': 0.2,
            'min_sep': 0.40, 'align_tol': 0.10, 'z_tol': 0.04, 'settle_time': 2.0,
            'sep_guard': 0.50, 'sep_push': 1.0, 'sep_max_shift': 0.15,
            'max_descent': 0.30,
            'max_start_offset': 0.35,
            'rate': 25.0, 'hold_s': 3.0, 'land': True,
            'start_timeout': 40.0, 'land_timeout': 15.0, 'task_timeout': 120.0,
            'report_file': '',
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.names = [str(s).strip('/') for s in g('drones') if s]
        if not self.names:
            raise RuntimeError(f'{name}_node needs drones:=[...]')
        self.formation = str(g('formation')).strip().lower()
        if self.formation not in ('line', 'circle'):
            raise RuntimeError(f"formation must be line or circle, got '{self.formation}'")
        self.circle = self.formation == 'circle'
        self.wp = WaveParams(
            z0=float(g('line_z')), amp=float(g('wave_amplitude')), period=float(g('wave_period')),
            phase_step_deg=float(g('phase_step_deg')), cycles=float(g('wave_cycles')),
            ramp_time=float(g('ramp_time')), k_sigma=float(g('k_sigma')),
            min_sep=float(g('min_sep')), align_tol=float(g('align_tol')), z_tol=float(g('z_tol')),
            settle_time=float(g('settle_time')),
            shape=self.formation, circle_period=float(g('circle_period')), k_wave=int(g('k_wave')),
            ccw=bool(g('ccw')), centre=(float(g('line_x')), float(g('line_y'))),
            clock=str(g('clock')).strip().lower(), sync_a=float(g('sync_a')), sync_b=float(g('sync_b')),
            sync_d=float(g('sync_d')), sync_rate_min=float(g('sync_rate_min')))
        if self.wp.clock not in ('leader', 'tcpf'):
            raise RuntimeError(f"clock must be leader or tcpf, got '{self.wp.clock}'")
        T = stretch_period(self.wp, float(g('max_descent')))
        if T > self.wp.period + 1e-6:
            self.get_logger().warn(f'wave period {self.wp.period:.2f} s needs '
                                   f'{2 * math.pi * self.wp.amp / self.wp.period:.2f} m/s; stretched '
                                   f'to {T:.2f} s for the {g("max_descent")} m/s descent limit')
            self.wp.period = T
        self.line = (float(g('line_x')), float(g('line_y')), float(g('line_dir')), float(g('delta')))
        self.radius = float(g('circle_radius')) or circle_radius(len(self.names), float(g('delta')))
        self.view = camera_view(self.wp.z0 + self.wp.amp, float(g('camera_height')),
                                float(g('camera_hfov')), float(g('image_aspect')))
        self.marker_margin = float(g('marker_margin'))
        self.max_descent = float(g('max_descent'))
        self.max_start_offset = float(g('max_start_offset'))
        self.dt_nom = 1.0 / float(g('rate'))
        self.hold_s, self.land = float(g('hold_s')), bool(g('land'))
        self.start_timeout, self.land_timeout = float(g('start_timeout')), float(g('land_timeout'))
        self.task_timeout = float(g('task_timeout'))
        self.report_file = str(g('report_file'))
        self.sep_guard, self.sep_push = float(g('sep_guard')), float(g('sep_push'))
        self.sep_max_shift = float(g('sep_max_shift'))
        self._sep_close = set()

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
            self.ref_pub[ns] = self.create_publisher(MultiDOFJointTrajectoryPoint,
                                                     f'/{ns}/trajectory_ref', 10)
            self.land_pub[ns] = self.create_publisher(Empty, f'/{ns}/land', 10)
        self.status_pub = self.create_publisher(Float64MultiArray, f'/{name}/status', 10)
        self.events = EventPub(self, f'/{name}/events')
        self._paused = False

        self.state = 'WAIT'
        self.leader = None
        self.t_state = None
        self.t_prev = None
        self.rec = dict(t=[], phase=[], sigma=[], paused=[], tL=[], spread=[], ref=[], est=[], gt=[])
        self.finished = False
        self.result = 1
        self.create_timer(self.dt_nom, self._tick)
        self.get_logger().info(
            'Wave clock: shared virtual clock (TCPF, per drone; consensus a {:g}, rate damping b {:g}, '
            'path brake d {:g}, rate {:g}-1.0)'.format(
                self.wp.sync_a, self.wp.sync_b, self.wp.sync_d, self.wp.sync_rate_min)
            if self.wp.clock == 'tcpf' else f'Wave clock: one leader clock (k_sigma {self.wp.k_sigma})')
        if self.circle:
            self.get_logger().info(
                f'Task 2 wave for {self.names}: circle r {self.radius:.3f} m about '
                f'({self.wp.centre[0]:+.2f}, {self.wp.centre[1]:+.2f}), {self._ring_desc()}, '
                f'k_wave {self.wp.k_wave}; z0 {self.wp.z0} m, A {self.wp.amp} m, T {self.wp.period:.2f} s, '
                f'{self.wp.cycles:g} cycles, k_sigma {self.wp.k_sigma}; camera sees +-{self.view[0]:.2f} x '
                f'+-{self.view[1]:.2f} m at z {self.wp.z0 + self.wp.amp:.2f} m')
        else:
            self.get_logger().info(
                f'Task 1 wave for {self.names}: z0 {self.wp.z0} m, A {self.wp.amp} m, T {self.wp.period:.2f} s, '
                f'{self.wp.cycles:g} cycles, phase step {self.wp.phase_step_deg:g} deg, k_sigma {self.wp.k_sigma}')

    def _ring_desc(self):
        if self.wp.circle_period <= 0:
            return 'static ring'
        return f'ring {"CCW" if self.wp.ccw else "CW"} {self.wp.circle_period:g} s per lap'

    @staticmethod
    def _pos(store, key, msg):
        p = msg.pose.pose.position
        store[key] = (p.x, p.y, p.z)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self, ns, r):
        msg = MultiDOFJointTrajectoryPoint()
        tf = Transform()
        tf.translation.x, tf.translation.y, tf.translation.z = (float(c) for c in r.pos)
        tf.rotation.w = 1.0
        vel, acc = Twist(), Twist()
        vel.linear.x, vel.linear.y, vel.linear.z = (float(c) for c in r.vel)
        acc.linear.x, acc.linear.y, acc.linear.z = (float(c) for c in r.acc)
        msg.transforms, msg.velocities, msg.accelerations = [tf], [vel], [acc]
        self.ref_pub[ns].publish(msg)

    def _publish_all(self, L):
        refs, close = separation_guard({ns: L.ref(ns) for ns in self.names}, self.est, self.sep_guard,
                                       self.sep_push, self.sep_max_shift)
        now_close = {(a, b) for a, b, _ in close}
        for a, b, d in close:
            if (a, b) not in self._sep_close:
                msg = f'{a}-{b} {d * 100:.0f} cm apart (< {self.sep_guard * 100:.0f}): pushing their references apart'
                self.get_logger().warn(f'separation guard: {msg}')
                self.events('separation_guard', msg)
        for a, b in self._sep_close - now_close:
            self.events('separation_guard_clear', f'{a}-{b}')
        self._sep_close = now_close
        for ns in self.names:
            self._publish(ns, refs[ns])

    def _set_state(self, s, now):
        self.get_logger().info(f'{self.state} -> {s}')
        self.events('state', f'{self.state} -> {s}')
        self.state, self.t_state = s, now

    def _land_all(self):
        for ns in self.names:
            self.land_pub[ns].publish(Empty())

    def _tick(self):
        now = self.now()
        if self.t_state is None:
            self.t_state = now
        dt = 0.0 if self.t_prev is None else min(max(now - self.t_prev, 0.0), 2 * self.dt_nom)
        self.t_prev = now
        log = self.get_logger()

        if self.state == 'WAIT':
            if all(self.est[ns] is not None and self.mode[ns] == 'HOLD' for ns in self.names):
                self._start(now)
            elif now - self.t_state > self.start_timeout:
                log.error(f'Drones not airborne in HOLD after {self.start_timeout:.0f} s: {self.mode}')
                self._land_all()
                self._set_state('LANDING', now)
            return

        if self.state in ('WAVE', 'POST'):
            down = [ns for ns in self.names if self.mode[ns] not in ('HOLD', 'TAKEOFF')]
            if down:
                log.error(f'{down} left HOLD ({[self.mode[n] for n in down]}): aborting, landing all')
                self.events('abort', f'{down} left HOLD: landing all')
                self._land_all()
                self._set_state('LANDING', now)
                return

        if self.state == 'WAVE':
            L = self.leader
            was = L.phase
            L.step(dt, {ns: self.est[ns] for ns in self.names})
            if L.phase != was:
                self.events('phase', f'{was} -> {L.phase} at t_L={L.t_L:.1f}s')
            if bool(L.paused_sep) != self._paused:
                self._paused = bool(L.paused_sep)
                self.events('paused_for_separation' if self._paused else 'resumed',
                            f'min distance {L.min_dist:.2f} m at t_L={L.t_L:.1f}s')
            if was == 'HOLD' and L.phase == 'TASK':
                log.info(f'All drones at {self.wp.z0:.2f} m on their slots for {self.wp.settle_time:.0f} s: '
                         f'starting the wave')
            elif L.phase == 'HOLD' and now - self._last_wait_log > 2.0:
                self._last_wait_log = now
                log.info(f'Waiting for altitude / slots: worst xy {L.hold_err[0] * 100:.1f} cm '
                         f'(< {self.wp.align_tol * 100:.0f}), z {L.hold_err[1] * 100:.1f} cm '
                         f'(< {self.wp.z_tol * 100:.0f})')
            self._publish_all(L)
            self._record(now, L.phase, L)
            self.status_pub.publish(Float64MultiArray(data=[
                {'HOLD': 0.0, 'TASK': 1.0, 'DONE': 2.0}[L.phase], L.t_L, L.sigma, L.ramp,
                L.e_max, L.min_dist if math.isfinite(L.min_dist) else -1.0, float(L.paused_sep)]))
            if L.phase == 'DONE':
                log.info(f'Wave done ({L.t_L:.1f} s leader time in {L.t_task:.1f} s); '
                         f'holding {self.hold_s:.0f} s')
                self._set_state('POST', now)
            elif now - self.t_state > self.task_timeout:
                log.error(f'Wave did not finish in {self.task_timeout:.0f} s (phase {L.phase}); landing')
                self.events('timeout', f'wave not finished in {self.task_timeout:.0f} s (phase {L.phase})')
                self._report()
                self._land_all()
                self._set_state('LANDING', now)
            return

        if self.state == 'POST':
            self._publish_all(self.leader)
            self._record(now, 'POST', self.leader)
            if now - self.t_state >= self.hold_s:
                self.result = self._report()
                if self.land:
                    log.info('Landing')
                    self._land_all()
                    self._set_state('LANDING', now)
                else:
                    self.finished = True
            return

        if self.state == 'LANDING':
            if all(self.mode[ns] in ('LANDED', 'WAIT_LOCK') for ns in self.names):
                log.info('All drones landed')
                self.finished = True
            elif now - self.t_state > self.land_timeout:
                log.warn(f'Landing timeout, modes {self.mode}')
                self.finished = True

    def _start(self, now):
        log = self.get_logger()
        lx, ly, ldir, delta = self.line
        if self.circle:
            slots = circle_slots(len(self.names), (lx, ly), self.radius)
        else:
            slots = line_slots(len(self.names), (lx, ly), ldir, delta)
        pos = {ns: self.est[ns][:2] for ns in self.names}
        idx = assign_slots(pos, slots)
        slot_of = {ns: slots[idx[ns]] for ns in self.names}
        worst = max(math.dist(pos[ns], slot_of[ns]) for ns in self.names)
        log.info('Slots: ' + ', '.join(f'{ns}->#{idx[ns]} ({slot_of[ns][0]:+.2f}, {slot_of[ns][1]:+.2f})'
                                       for ns in self.names))
        probs = validate(self.wp, slot_of, idx, max_descent=self.max_descent,
                         view_half=self.view if self.circle else None, view_margin=self.marker_margin)
        if worst > self.max_start_offset:
            probs.append(f'a drone is {worst:.2f} m from its slot (max_start_offset '
                         f'{self.max_start_offset} m): assemble the {self.formation} first')
        if probs:
            for p in probs:
                log.error(f'Refusing the wave: {p}')
            self._land_all()
            self._set_state('LANDING', now)
            return
        self.leader = WaveLeader(self.wp, slot_of, idx)
        self.slot_index = idx
        self._last_wait_log = now
        self._set_state('WAVE', now)

    def _record(self, t, phase, L):
        self.rec['t'].append(t)
        self.rec['phase'].append(phase)
        self.rec['sigma'].append(L.sigma)
        self.rec['paused'].append(bool(L.paused_sep))
        self.rec['tL'].append(L.t_L)
        self.rec['spread'].append(L.spread)
        self.rec['ref'].append([L.ref(ns).pos for ns in self.names])
        self.rec['est'].append([self.est[ns] for ns in self.names])
        self.rec['gt'].append([self.gt[ns] if self.gt[ns] is not None else (np.nan,) * 3
                               for ns in self.names])

    def _report(self):
        names, N = self.names, len(self.names)
        if not self.rec['t']:
            self.get_logger().error('No samples recorded')
            return 1
        T_sim = np.array(self.rec['t'])
        T = T_sim - T_sim[0]
        ph = np.array(self.rec['phase'])
        R, E, G = (np.array(self.rec[k], float) for k in ('ref', 'est', 'gt'))
        have_gt = np.isfinite(G).all()
        A = G if have_gt else E
        src = 'ground truth' if have_gt else 'EKF'
        if self.circle:
            lines = ['================ TASK 2 WAVE REPORT (SMC + virtual leader) ================',
                     f'{N} drones; circle r {self.radius * 100:.1f} cm, {self._ring_desc()}, k_wave '
                     f'{self.wp.k_wave}; wave A {self.wp.amp * 100:.0f} cm, T {self.wp.period:.2f} s, '
                     f'{self.wp.cycles:g} cycles; source {src}']
        else:
            lines = ['================ TASK 1 WAVE REPORT (SMC + virtual leader) ================',
                     f'{N} drones; wave A {self.wp.amp * 100:.0f} cm, T {self.wp.period:.2f} s, '
                     f'{self.wp.cycles:g} cycles, phase step {self.wp.phase_step_deg:g} deg; source {src}']
        task = ph == 'TASK'
        if task.any():
            dz = (A[task, :, 2] - R[task, :, 2]) * 100
            dxy = np.linalg.norm(A[task, :, :2] - R[task, :, :2], axis=2) * 100
            lines.append('Wave z tracking (actual - reference), cm:')
            for i, nm in enumerate(names):
                lines.append(f'  {nm}: z rms {np.sqrt(np.mean(dz[:, i] ** 2)):4.1f}  max '
                             f'{np.abs(dz[:, i]).max():4.1f}   xy rms {np.sqrt(np.mean(dxy[:, i] ** 2)):4.1f}'
                             f'  max {dxy[:, i].max():4.1f}')
            lines.append(f'  all : z rms {np.sqrt(np.mean(dz ** 2)):4.1f}  max {np.abs(dz).max():4.1f}   '
                         f'xy rms {np.sqrt(np.mean(dxy ** 2)):4.1f}  max {dxy.max():4.1f}')
            if self.circle:
                lines += self._circle_stats(A[task], R[task])
            sig = np.array(self.rec['sigma'])[task][1:] if task.sum() > 1 else np.array([0.0])
            paused = np.array(self.rec['paused'])[task]
            dur = T[task][-1] - T[task][0]
            lines.append(f'Leader clock: sigma mean {sig.mean():.3f} min {sig.min():.3f}; wave took '
                         f'{dur:.1f} s for {self.rec["tL"][-1]:.1f} s of leader time; '
                         f'paused for separation {paused.mean() * 100:.1f}% of samples')
            if self.wp.clock == 'tcpf':
                spread = np.array(self.rec['spread'])[task]
                lines.append(f'Shared clock (TCPF): drone clocks max {spread.max() * 1000:.0f} ms apart '
                             f'(mean {spread.mean() * 1000:.0f} ms); sigma above = the slowest drone\'s rate')
        else:
            lines.append('The wave never started (drones never aligned within align_tol)')
        if N > 1:
            iu = np.triu_indices(N, 1)
            D = np.linalg.norm(A[:, :, None, :] - A[:, None, :, :], axis=3)[:, iu[0], iu[1]]
            k, q = np.unravel_index(np.argmin(D), D.shape)
            lines.append(f'Closest approach: {D[k, q] * 100:.1f} cm ({names[iu[0][q]]}-{names[iu[1][q]]} '
                         f'at t={T[k]:.1f} s, {ph[k]})')
        post = ph == 'POST'
        if post.any():
            dxy = np.linalg.norm(A[post, :, :2] - R[post, :, :2], axis=2) * 100
            dz = np.abs(A[post, :, 2] - R[post, :, 2]) * 100
            lines.append(f'{self.formation.capitalize()} hold after the wave, mean xy / z error, cm: ' + ', '.join(
                f'{nm} {dxy[:, i].mean():.1f} / {dz[:, i].mean():.1f}' for i, nm in enumerate(names)))
        for ln in lines:
            self.get_logger().info(ln)
        if self.report_file:
            with open(self.report_file, 'w') as fh:
                fh.write('\n'.join(lines) + '\n')
        return 0 if task.any() else 1

    def _circle_stats(self, A, R):
        c = np.asarray(self.wp.centre, float)
        rad = (np.linalg.norm(A[:, :, :2] - c, axis=2) - self.radius) * 100
        order = sorted(self.names, key=lambda d: self.slot_index[d])
        col = [self.names.index(d) for d in order]
        ang = np.arctan2(A[:, col, 1] - c[1], A[:, col, 0] - c[0])
        ang_r = np.arctan2(R[:, col, 1] - c[1], R[:, col, 0] - c[0])
        wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi  # noqa: E731
        sp = np.degrees(wrap((np.roll(ang, -1, axis=1) - ang) - (np.roll(ang_r, -1, axis=1) - ang_r)))
        if len(col) == 2:
            sp = sp[:, :1]
        return [f'Radial error (|p_xy - c| - r), cm: rms {np.sqrt(np.mean(rad ** 2)):.1f}  max '
                f'{np.abs(rad).max():.1f}  (' + ', '.join(
                    f'{nm} {np.sqrt(np.mean(rad[:, i] ** 2)):.1f}' for i, nm in enumerate(self.names)) + ')',
                f'Neighbour spacing error (actual - reference angle), deg: rms {np.sqrt(np.mean(sp ** 2)):.1f}'
                f'  max {np.abs(sp).max():.1f}  (pairs ' + ', '.join(
                    f'{order[k]}-{order[(k + 1) % len(order)]}' for k in range(sp.shape[1])) + ')']


Task1Wave = WaveTask


def _main(formation, name, args=None):
    rclpy.init(args=args)
    node = WaveTask(formation, name)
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


def main(args=None):
    _main('line', 'task1_wave', args)


def main_task2(args=None):
    _main('circle', 'task2_wave', args)


if __name__ == '__main__':
    main()
