#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Empty, String


class CrossingTest(Node):

    def __init__(self):
        super().__init__('crossing_test')
        self.declare_parameter('drones', ['pluto_1', 'pluto_2'])
        self.declare_parameter('z_levels', [0.7, 0.9])
        self.declare_parameter('pass_offset', 0.3)
        self.declare_parameter('body_size', 0.165)
        self.declare_parameter('speed', 0.25)
        self.declare_parameter('cycles', 2)
        self.declare_parameter('hold_time', 4.0)
        self.declare_parameter('tolerance', 0.10)
        self.declare_parameter('move_timeout', 25.0)
        self.declare_parameter('swap_error_threshold', 0.15)
        self.declare_parameter('land_at_end', False)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.drones = [str(d).strip('/') for d in g('drones')]
        self.z_levels = [float(z) for z in g('z_levels')]
        if len(self.drones) < 2 or len(self.z_levels) != len(self.drones):
            raise ValueError('need >= 2 drones and one z_level per drone')
        self.pass_offset = float(g('pass_offset'))
        self.body_size = float(g('body_size'))
        self.speed = float(g('speed'))
        self.cycles = int(g('cycles'))
        self.hold_time = float(g('hold_time'))
        self.tol = float(g('tolerance'))
        self.move_timeout = float(g('move_timeout'))
        self.swap_thr = float(g('swap_error_threshold'))
        self.land_at_end = bool(g('land_at_end'))

        self.est = {d: None for d in self.drones}
        self.truth = {d: None for d in self.drones}
        self.mode = {d: None for d in self.drones}
        self.sp = {d: None for d in self.drones}
        self.sp_pub, self.land_pub = {}, {}
        for d in self.drones:
            self.create_subscription(Odometry, f'/{d}/state_estimate',
                                     lambda m, k=d: self._pos_cb(self.est, k, m), 10)
            self.create_subscription(Odometry, f'/{d}/ground_truth/odom',
                                     lambda m, k=d: self._pos_cb(self.truth, k, m), 10)
            self.create_subscription(String, f'/{d}/flight_mode',
                                     lambda m, k=d: self.mode.__setitem__(k, m.data), 10)
            self.sp_pub[d] = self.create_publisher(PoseStamped, f'/{d}/setpoint', 10)
            self.land_pub[d] = self.create_publisher(Empty, f'/{d}/land', 10)

        self.phase = 'WAIT'
        self.phase_idx = -1
        self.goals = {}
        self.legs = {}
        self.phase_start = None
        self.settle_start = None
        self.home = None
        self.max_err = {d: 0.0 for d in self.drones}
        self.swap_events = {d: 0 for d in self.drones}
        self._in_swap = {d: False for d in self.drones}
        self.min_sep = math.inf
        self.contacts = 0
        self._touching = False
        self.results = []
        self.dt = 0.05
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'Crossing test for {self.drones}; waiting for all in HOLD')

    @staticmethod
    def _pos_cb(store, key, msg):
        p = msg.pose.pose.position
        store[key] = (p.x, p.y, p.z)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self, d):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.sp[d]
        msg.pose.orientation.w = 1.0
        self.sp_pub[d].publish(msg)

    def _update_metrics(self):
        for d in self.drones:
            e, t = self.est[d], self.truth[d]
            if e is None or t is None:
                continue
            err = math.dist(e, t)
            self.max_err[d] = max(self.max_err[d], err)
            if err > self.swap_thr and not self._in_swap[d]:
                self.swap_events[d] += 1
                self.get_logger().error(
                    f'{d}: estimate is {err * 100:.0f} cm from truth -- possible marker swap')
            self._in_swap[d] = err > self.swap_thr
        touching = False
        for i, a in enumerate(self.drones):
            for b in self.drones[i + 1:]:
                if self.truth[a] and self.truth[b]:
                    self.min_sep = min(self.min_sep, math.dist(self.truth[a], self.truth[b]))
                    dx, dy, dz = (abs(p - q) for p, q in zip(self.truth[a], self.truth[b]))
                    if dx < self.body_size and dy < self.body_size and dz < 0.05:
                        touching = True
                        if not self._touching:
                            self.get_logger().error(f'{a} and {b} bodies are touching')
        if touching and not self._touching:
            self.contacts += 1
        self._touching = touching

    def _start_phase(self, idx):
        self.phase_idx = idx
        n = len(self.drones)
        if idx == 0:
            self.goals = {d: (*self.home[d][:2], z) for d, z in zip(self.drones, self.z_levels)}
            label = 'separate heights'
        else:
            self.goals = {}
            for i, d in enumerate(self.drones):
                hx, hy = self.home[self.drones[(i + idx) % n]][:2]
                self.goals[d] = (hx, hy, self.z_levels[i])
            label = f'crossing {idx}/{self.cycles}'
        self.legs = {}
        for d in self.drones:
            sx, sy = self.sp[d][0], self.sp[d][1]
            gx, gy, gz = self.goals[d]
            length = math.hypot(gx - sx, gy - sy)
            if idx == 0 or self.pass_offset <= 0.0 or length < 1e-3:
                self.legs[d] = []
                continue
            lx, ly = -(gy - sy) / length, (gx - sx) / length
            half = 0.5 * self.pass_offset
            self.legs[d] = [((sx + gx) / 2 + lx * half, (sy + gy) / 2 + ly * half, gz)]
        self.phase = 'MOVE'
        self.phase_start = self.now()
        self.settle_start = None
        self.get_logger().info(f'--- {label}: ' + ', '.join(
            f'{d}->({g[0]:+.2f},{g[1]:+.2f},{g[2]:.2f})' for d, g in self.goals.items()))

    def step(self):
        if self.phase == 'DONE':
            return
        if any(m in ('LAND', 'LANDED') for m in self.mode.values()) and self.phase != 'WAIT':
            self.get_logger().error(f'A drone left HOLD: {self.mode}. Aborting.')
            self._finish(aborted=True)
            return
        if self.phase == 'WAIT':
            if all(m == 'HOLD' for m in self.mode.values()) and all(self.est.values()):
                self.home = dict(self.est)
                for d in self.drones:
                    self.sp[d] = list(self.est[d])
                self._start_phase(0)
            return

        self._update_metrics()
        stepl = self.speed * self.dt
        for d in self.drones:
            goal = self.legs[d][0] if self.legs[d] else self.goals[d]
            diff = [g - s for g, s in zip(goal, self.sp[d])]
            dist = math.sqrt(sum(v * v for v in diff))
            self.sp[d] = list(goal) if dist <= stepl else \
                [s + v / dist * stepl for s, v in zip(self.sp[d], diff)]
            if self.legs[d] and self.sp[d] == list(goal):
                self.legs[d].pop(0)
            self._publish(d)

        now = self.now()
        if self.phase == 'MOVE':
            arrived = all(self.est[d] and math.dist(self.est[d], self.goals[d]) < self.tol
                          and self.sp[d] == list(self.goals[d]) for d in self.drones)
            if arrived:
                self.phase = 'SETTLE'
                self.settle_start = now
            elif now - self.phase_start > self.move_timeout:
                self.get_logger().error('Phase timed out')
                self._record()
                self._finish(aborted=True)
        elif self.phase == 'SETTLE' and now - self.settle_start >= self.hold_time:
            self._record()
            if self.phase_idx >= self.cycles:
                self._finish()
            else:
                self._start_phase(self.phase_idx + 1)

    def _record(self):
        row = {d: (math.dist(self.truth[d], self.goals[d]) if self.truth[d] else math.nan)
               for d in self.drones}
        self.results.append((self.phase_idx, row))
        self.get_logger().info(f'phase {self.phase_idx} final error (truth vs goal): ' + ', '.join(
            f'{d}={e * 100:.1f} cm' for d, e in row.items()))

    def _finish(self, aborted=False):
        self.phase = 'DONE'
        log = self.get_logger()
        log.info('================ CROSSING TEST RESULT ================')
        for d in self.drones:
            log.info(f'{d}: max estimate error {self.max_err[d] * 100:.1f} cm, '
                     f'suspected swaps {self.swap_events[d]}')
        log.info(f'min 3-D separation between drones: {self.min_sep * 100:.1f} cm, '
                 f'body contacts: {self.contacts}')
        worst_final = max((e for _, r in self.results for e in r.values()), default=math.nan)
        ok = (not aborted and not any(self.swap_events.values()) and self.contacts == 0
              and len(self.results) == self.cycles + 1 and worst_final < 2 * self.tol)
        log.info(f'worst final position error: {worst_final * 100:.1f} cm')
        (log.info if ok else log.error)('RESULT: ' + ('PASS' if ok else 'FAIL'))
        if self.land_at_end:
            for d in self.drones:
                self.land_pub[d].publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = CrossingTest()
    try:
        while rclpy.ok() and node.phase != 'DONE':
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
