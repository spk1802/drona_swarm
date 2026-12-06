#!/usr/bin/env python3
import subprocess

import rclpy
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String


class Disturbance(Node):
    def __init__(self):
        super().__init__('disturbance')
        defaults = {
            'drones': [''], 'world': 'pluto_world',
            'mass': 0.054,
            'min_z': 0.75,
            'start_delay': 2.0,
            'wind_ax': 0.3, 'wind_ay': 0.0, 'wind_az': 0.0,
            'gust_drone': 'pluto_1',
            'gust_ax': 0.8, 'gust_ay': 0.0, 'gust_az': 0.0,
            'gust_t': 8.0, 'gust_s': 3.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.names = [str(s).strip('/') for s in g('drones') if s]
        if not self.names:
            raise RuntimeError('disturbance_node needs drones:=[...]')
        self.world, self.mass = str(g('world')), float(g('mass'))
        self.min_z, self.start_delay = float(g('min_z')), float(g('start_delay'))
        self.wind = (float(g('wind_ax')), float(g('wind_ay')), float(g('wind_az')))
        self.gust_drone = str(g('gust_drone')).strip('/')
        self.gust = (float(g('gust_ax')), float(g('gust_ay')), float(g('gust_az')))
        self.gust_t, self.gust_s = float(g('gust_t')), float(g('gust_s'))

        self.z = {ns: None for ns in self.names}
        self.mode = {ns: None for ns in self.names}
        self.pub = {}
        for ns in self.names:
            self.create_subscription(Odometry, f'/{ns}/ground_truth/odom',
                                     lambda m, k=ns: self.z.__setitem__(k, m.pose.pose.position.z), 10)
            self.create_subscription(String, f'/{ns}/flight_mode',
                                     lambda m, k=ns: self.mode.__setitem__(k, m.data), 10)
            self.pub[ns] = self.create_publisher(Vector3, f'/{ns}/disturbance_accel', 10)
        self.state = 'WAIT'
        self.t_mark = None
        self.applied = {ns: (0.0, 0.0, 0.0) for ns in self.names}
        self.finished = False
        self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'wind {self.wind} m/s^2 on {self.names}, gust {self.gust} m/s^2 on {self.gust_drone} '
            f'for {self.gust_s:.1f} s at +{self.gust_t:.1f} s (mass {self.mass * 1000:.0f} g)')

    def _gz(self, topic, msgtype, payload):
        cmd = ['gz', 'topic', '-t', f'/world/{self.world}/{topic}', '-m', msgtype, '-p', payload]
        try:
            subprocess.run(cmd, check=True, timeout=5.0, capture_output=True)
        except (subprocess.SubprocessError, FileNotFoundError) as exc:
            self.get_logger().error(f'gz topic failed ({" ".join(cmd)}): {exc}')

    def _set(self, ns, acc):
        self._gz('wrench/clear', 'gz.msgs.Entity', f'name: "{ns}", type: MODEL')
        if any(abs(a) > 1e-9 for a in acc):
            f = [self.mass * a for a in acc]
            self._gz('wrench/persistent', 'gz.msgs.EntityWrench',
                     f'entity: {{name: "{ns}", type: MODEL}}, '
                     f'wrench: {{force: {{x: {f[0]:.6f}, y: {f[1]:.6f}, z: {f[2]:.6f}}}}}')
        self.applied[ns] = tuple(acc)
        self.get_logger().info(f'{ns}: disturbance {tuple(round(a, 3) for a in acc)} m/s^2 '
                               f'({self.mass * 1000 * (sum(a * a for a in acc) ** 0.5):.1f} mN)')

    def clear_all(self):
        for ns in self.names:
            if any(self.applied[ns]):
                self._set(ns, (0.0, 0.0, 0.0))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        now = self.now()
        for ns in self.names:
            self.pub[ns].publish(Vector3(x=self.applied[ns][0], y=self.applied[ns][1], z=self.applied[ns][2]))
        if self.state == 'OFF':
            return
        if self.state != 'WAIT' and any(self.mode[ns] in ('LAND', 'LANDED') for ns in self.names):
            self.get_logger().info('Landing started: clearing all disturbances')
            self.clear_all()
            self.state = 'OFF'
            return
        if self.state == 'WAIT':
            if all(self.mode[ns] == 'HOLD' and self.z[ns] is not None and self.z[ns] > self.min_z
                   for ns in self.names):
                self.state, self.t_mark = 'ARMED', now
                self.get_logger().info(f'All drones at altitude: wind in {self.start_delay:.1f} s')
        elif self.state == 'ARMED' and now - self.t_mark >= self.start_delay:
            for ns in self.names:
                self._set(ns, self.wind)
            self.state, self.t_mark = 'WIND', now
        elif self.state == 'WIND' and self.gust_s > 0 and self.gust_drone in self.names \
                and now - self.t_mark >= self.gust_t:
            self._set(self.gust_drone, tuple(w + g for w, g in zip(self.wind, self.gust)))
            self.state, self.t_mark = 'GUST', now
        elif self.state == 'GUST' and now - self.t_mark >= self.gust_s:
            self._set(self.gust_drone, self.wind)
            self.state, self.gust_s = 'WIND', 0.0


def main(args=None):
    rclpy.init(args=args)
    node = Disturbance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.clear_all()
        except Exception:      # noqa: BLE001 -- best effort on shutdown
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
