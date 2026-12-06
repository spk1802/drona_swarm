#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Empty, String


class SwarmHover(Node):

    def __init__(self):
        super().__init__('swarm_hover')
        params = {
            'drone_namespaces': ['pluto_1', 'pluto_2'],
            'target_z': 0.5,
            'hold_time': 15.0,
            'tolerance': 0.15,
            'lock_settle_time': 2.0,
            'takeoff_timeout': 25.0,
            'state_timeout': 0.5,
            'rate_hz': 20.0,
        }
        for k, v in params.items():
            self.declare_parameter(k, v)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.ns = [str(n).strip('/') for n in p('drone_namespaces')]
        self.target_z = float(p('target_z'))
        self.hold_time = float(p('hold_time'))
        self.tol = float(p('tolerance'))
        self.settle = float(p('lock_settle_time'))
        self.takeoff_timeout = float(p('takeoff_timeout'))
        self.state_timeout = float(p('state_timeout'))

        self.pos = {n: None for n in self.ns}
        self.pos_t = {n: None for n in self.ns}
        self.vision = {n: False for n in self.ns}
        self.mode = {n: None for n in self.ns}
        self.start = {}
        self.sp_pub, self.land_pub = {}, {}
        for n in self.ns:
            self.create_subscription(Odometry, f'/{n}/state_estimate',
                                     lambda m, k=n: self.odom_cb(k, m), 10)
            self.create_subscription(Bool, f'/{n}/state_estimate/vision_ok',
                                     lambda m, k=n: self.vision.__setitem__(k, m.data), 10)
            self.create_subscription(String, f'/{n}/flight_mode',
                                     lambda m, k=n: self.mode_cb(k, m), 10)
            self.sp_pub[n] = self.create_publisher(PoseStamped, f'/{n}/setpoint', 10)
            self.land_pub[n] = self.create_publisher(Empty, f'/{n}/land', 10)

        self.state = 'WAIT_LOCK'
        self.t_state = self.now()
        self.locked_since = None
        self.last_wait_log = 0.0
        self.create_timer(1.0 / float(p('rate_hz')), self.step)
        self.get_logger().info(
            f'Swarm hover for {self.ns}: target_z {self.target_z} m, hold {self.hold_time} s')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def odom_cb(self, ns, msg):
        q = msg.pose.pose.position
        self.pos[ns] = (q.x, q.y, q.z)
        self.pos_t[ns] = self.now()

    def mode_cb(self, ns, msg):
        if msg.data != self.mode[ns]:
            self.get_logger().info(f'[{ns}] flight_mode: {msg.data}')
        self.mode[ns] = msg.data

    def set_state(self, s, why=''):
        self.get_logger().warn(f'{self.state} -> {s} {why}')
        self.state = s
        self.t_state = self.now()

    def fresh(self, ns):
        return self.pos_t[ns] is not None and self.now() - self.pos_t[ns] <= self.state_timeout

    def land_all(self, why):
        for n in self.ns:
            self.land_pub[n].publish(Empty())
        self.set_state('DONE', why)

    def publish_setpoints(self):
        stamp = self.get_clock().now().to_msg()
        for n in self.ns:
            m = PoseStamped()
            m.header.stamp = stamp
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y = self.start[n]
            m.pose.position.z = self.target_z
            m.pose.orientation.w = 1.0
            self.sp_pub[n].publish(m)

    def step(self):
        now = self.now()
        if self.state == 'DONE':
            return

        if self.state == 'WAIT_LOCK':
            ready = [n for n in self.ns if self.fresh(n) and self.vision[n]]
            if len(ready) < len(self.ns):
                self.locked_since = None
                if now - self.last_wait_log > 3.0:
                    self.last_wait_log = now
                    missing = [n for n in self.ns if n not in ready]
                    self.get_logger().info(f'waiting for WhyCon lock on {missing}')
                return
            if self.locked_since is None:
                self.locked_since = now
            if now - self.locked_since < self.settle:
                return
            self.start = {n: (self.pos[n][0], self.pos[n][1]) for n in self.ns}
            self.get_logger().info('start points: ' + ', '.join(
                f'{n}=({x:+.2f}, {y:+.2f})' for n, (x, y) in self.start.items()))
            self.set_state('TAKEOFF', '(all drones locked)')
            return

        bad = [n for n in self.ns if self.mode[n] in ('LAND', 'LANDED') and now - self.t_state > 1.0]
        if bad:
            self.land_all(f'(failsafe on {bad})')
            return
        self.publish_setpoints()

        errs = {}
        for n in self.ns:
            if self.pos[n] is None:
                errs[n] = float('inf')
                continue
            x0, y0 = self.start[n]
            errs[n] = math.dist(self.pos[n], (x0, y0, self.target_z))
        all_ok = all(self.mode[n] == 'HOLD' and errs[n] < self.tol for n in self.ns)

        if self.state == 'TAKEOFF':
            if all_ok:
                self.set_state('HOLD', f'(all within {self.tol} m, hovering {self.hold_time} s)')
            elif now - self.t_state > self.takeoff_timeout:
                self.land_all('(take-off timeout: ' + ', '.join(
                    f'{n} {self.mode[n]} err {errs[n]:.2f} m' for n in self.ns) + ')')
        elif self.state == 'HOLD' and now - self.t_state >= self.hold_time:
            self.land_all('(hover done, landing)')


def main(args=None):
    rclpy.init(args=args)
    node = SwarmHover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
