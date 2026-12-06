#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Transform, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

from drona_controller.formation import vf_cbf as vc


class SwarmHold(Node):
    def __init__(self):
        super().__init__('swarm_hold')
        g = lambda n, v: self.declare_parameter(n, v).value  # noqa: E731
        self.names = [str(s).strip('/') for s in g('drones', ['']) if s]
        flat = [float(v) for v in g('targets', [0.0])]
        self.hold_time = float(g('hold_time', 20.0))
        self.tol = float(g('tolerance', 0.15))
        self.lock_s = float(g('lock_s', 2.0))
        self.lock_timeout = float(g('lock_timeout', 60.0))
        self.assemble_timeout = float(g('assemble_timeout', 60.0))
        self.rate = float(g('rate', 50.0))
        speed = float(g('speed', 0.15))
        vz = float(g('vz', 0.15))
        self.carrot_reset = float(g('carrot_reset', 0.5))
        self.airborne_z = float(g('airborne_z', 0.10))
        box = [float(v) for v in g('box', [0.765, 1.07])]
        if not self.names or len(flat) != 3 * len(self.names):
            raise SystemExit(f'swarm_hold: drones {self.names} need 3 target values each, got {len(flat)}')
        self.targets = {n: tuple(flat[3 * i:3 * i + 3]) for i, n in enumerate(self.names)}
        z0 = self.targets[self.names[0]][2]
        self.vf = vc.VFConfig(formation='points', points=tuple(v for n in self.names for v in self.targets[n][:2]),
                              z0=z0, lift_z=float(g('lift_z', 0.35)), V_c=speed, V_t=speed,
                              k_s=float(g('k_s', 1.0)), V_z=vz, k_z=float(g('k_z', 1.5)),
                              v_tot=float(g('v_tot', 1.0)), a_max=float(g('a_max_ref', 0.6)))
        self.cbf = vc.CBFConfig(R_phys=float(g('drone_diagonal', 0.232)) / 2.0, margin=float(g('cbf_margin', 0.12)),
                                gamma=float(g('cbf_gamma', 3.0)), gamma_box=float(g('cbf_gamma_box', 2.0)),
                                v_max=float(g('v_max', 1.0)), v_max_z=vz,
                                box=tuple(box), z_max=float(g('z_max', 1.2)), box_on=bool(g('cbf_box', True)))
        self.pos = {n: None for n in self.names}
        self.vel = {n: np.zeros(3) for n in self.names}
        self.mode = {n: None for n in self.names}
        self.vis = {n: False for n in self.names}
        self.state, self.t_state = 'WAIT_LOCK', self.now()
        self.locked_since = self.hold_since = None
        self.asm = self.carrot = self.z0 = None
        self.t_last = None
        self.ref_pub, self.land_pub = {}, {}
        for n in self.names:
            self.create_subscription(Odometry, f'/{n}/state_estimate', lambda m, n=n: self._odom(n, m), 10)
            self.create_subscription(String, f'/{n}/flight_mode', lambda m, n=n: self._mode(n, m), 10)
            self.create_subscription(Bool, f'/{n}/state_estimate/vision_ok', lambda m, n=n: self._vis(n, m), 10)
            self.ref_pub[n] = self.create_publisher(MultiDOFJointTrajectoryPoint, f'/{n}/trajectory_ref', 10)
            self.land_pub[n] = self.create_publisher(Empty, f'/{n}/land', 10)
        self.create_timer(1.0 / self.rate, self.step)
        self.create_timer(2.0, self.status)
        self.get_logger().info(
            'swarm hold: ' + ', '.join(f'{n} -> ({t[0]:+.2f}, {t[1]:+.2f}, {t[2]:.2f})' for n, t in self.targets.items())
            + f'; {speed:g} m/s, CBF d_s {100 * self.cbf.d_s:.1f} cm, box +-{box[0]:.2f} x +-{box[1]:.2f} m; '
            f'hold {self.hold_time:g} s, tolerance {self.tol:g} m')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _odom(self, n, m):
        p, v = m.pose.pose.position, m.twist.twist.linear
        self.pos[n] = (p.x, p.y, p.z)
        self.vel[n] = np.array([v.x, v.y, v.z])

    def _mode(self, n, m):
        if m.data != self.mode[n]:
            self.get_logger().info(f'{n}: {self.mode[n]} -> {m.data}')
        self.mode[n] = m.data

    def _vis(self, n, m):
        self.vis[n] = bool(m.data)

    def _go(self, state, why=''):
        log = self.get_logger().warn if state == 'ABORT' else self.get_logger().info
        log(f'{self.state} -> {state} {why}')
        self.state, self.t_state = state, self.now()

    def err(self, n):
        return math.inf if self.pos[n] is None else math.dist(self.pos[n], self.targets[n])

    def land_all(self):
        for n in self.names:
            self.land_pub[n].publish(Empty())

    def _publish(self, n, p, v, a):
        msg = MultiDOFJointTrajectoryPoint()
        tf = Transform()
        tf.translation.x, tf.translation.y, tf.translation.z = (float(c) for c in p)
        tf.rotation.w = 1.0
        vel, acc = Twist(), Twist()
        vel.linear.x, vel.linear.y, vel.linear.z = (float(c) for c in v)
        acc.linear.x, acc.linear.y, acc.linear.z = (float(c) for c in a)
        msg.transforms, msg.velocities, msg.accelerations = [tf], [vel], [acc]
        self.ref_pub[n].publish(msg)

    def _measured(self):
        return np.array([np.array(self.pos[n]) - [0.0, 0.0, self.z0[i]] for i, n in enumerate(self.names)])

    def _start_assembly(self):
        self.z0 = np.zeros(len(self.names))
        self.vf.z0 = float(np.mean([self.targets[n][2] for n in self.names]))
        dt = 1.0 / self.rate
        self.asm = vc.VFCBFAssembly(len(self.names), self.vf, self.cbf, dt)
        P0 = self._measured()
        self.carrot = vc.Carrot(P0, dt, a_tau=0.15, reset_dist=self.carrot_reset)
        self.t_last = self.now()

    def _guide(self, now):
        dt = min(max(now - self.t_last, 1e-3), 3.0 / self.rate)
        self.t_last = now
        Pm = self._measured()
        v_safe = self.asm.step(Pm, None, P_field=self.carrot.p, dt=dt)
        pr, vr, ar = self.carrot.step(v_safe, Pm, dt=dt, can_reset=Pm[:, 2] > self.airborne_z)
        for i, n in enumerate(self.names):
            self._publish(n, pr[i] + [0.0, 0.0, self.z0[i]], vr[i], ar[i])

    def step(self):
        now = self.now()
        s = self.state
        if s == 'WAIT_LOCK':
            ready = all(self.mode[n] == 'WAIT_LOCK' and self.vis[n] and self.pos[n] is not None for n in self.names)
            self.locked_since = (self.locked_since or now) if ready else None
            if self.locked_since is not None and now - self.locked_since >= self.lock_s:
                self._start_assembly()
                self._go('ASSEMBLE', '(every drone locked: common take-off, then CBF-safe flight to the points; '
                         'starts ' + ', '.join(f'{n} ({self.pos[n][0]:+.2f}, {self.pos[n][1]:+.2f})'
                                               for n in self.names) + ')')
            elif now - self.t_state > self.lock_timeout:
                missing = [n for n in self.names if not (self.mode[n] == 'WAIT_LOCK' and self.vis[n])]
                self._go('DONE', f'(no common lock in {self.lock_timeout:g} s: {missing}; nothing took off)')
            return
        if s in ('ASSEMBLE', 'HOLD'):
            down = [n for n in self.names if self.mode[n] in ('LAND', 'LANDED')]
            if down:
                self.land_all()
                self._go('ABORT', f'({", ".join(down)} landed by itself: landing every drone)')
                return
            self._guide(now)
            if s == 'ASSEMBLE':
                if all(self.mode[n] == 'HOLD' and self.err(n) < self.tol for n in self.names):
                    self.hold_since = now
                    self._go('HOLD', f'(all within {100 * self.tol:.0f} cm: holding {self.hold_time:g} s; deadlocks '
                             f'{self.asm.stats.deadlocks}, QP infeasible {self.asm.stats.infeasible})')
                elif now - self.t_state > self.assemble_timeout:
                    self.land_all()
                    self._go('ABORT', f'(not all at their points after {self.assemble_timeout:g} s: ' + ', '.join(
                        f'{n} {100 * self.err(n):.0f} cm' for n in self.names) + ')')
            elif now - self.hold_since >= self.hold_time:
                self.land_all()
                self._go('LAND', '(hold done)')
            return
        if s in ('LAND', 'ABORT'):
            if all(self.mode[n] in ('LANDED', 'WAIT_LOCK', None) for n in self.names):
                self._go('DONE', '(every drone down)')
            elif now - self.t_state < 3.0:
                self.land_all()

    def min_separation(self):
        p = [np.array(self.pos[n]) for n in self.names if self.pos[n] is not None]
        return min((np.linalg.norm(a - b) for i, a in enumerate(p) for b in p[i + 1:]), default=math.inf)

    def status(self):
        if self.state == 'DONE':
            return
        sep = self.min_separation()
        self.get_logger().info(f'[{self.state}] ' + ', '.join(
            f'{n} {self.mode[n]} {"lock" if self.vis[n] else "NO LOCK"}'
            + (f' err {100 * self.err(n):.0f} cm' if self.pos[n] is not None else '') for n in self.names)
            + (f'; closest pair {100 * sep:.0f} cm' if sep < math.inf and len(self.names) > 1 else ''))


def main(args=None):
    rclpy.init(args=args)
    node = SwarmHold()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
