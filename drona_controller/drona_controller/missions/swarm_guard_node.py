#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String
from whycode_interfaces.msg import MarkerArray

from drona_controller.missions.collision_check import VERTICAL_AXIS, ContactLog, pair_gaps
from drona_controller.tools.events import EventPub

AIRBORNE = ('TAKEOFF', 'HOLD')
DOWN = ('LAND', 'LANDED')


def first_down(modes, flown):
    for ns, m in modes.items():
        if ns in flown and m in DOWN:
            return ns
    return None


class SwarmGuard(Node):
    def __init__(self):
        super().__init__('swarm_guard')
        self.names = [str(s).strip('/') for s in self.declare_parameter('drones', ['']).value if s]
        self.repeat_s = float(self.declare_parameter('repeat_s', 3.0).value)
        self.down_timeout = float(self.declare_parameter('down_timeout', 40.0).value)
        if not self.names:
            raise SystemExit('swarm_guard: drones:= is empty')
        self.modes = {ns: None for ns in self.names}
        self.flown = set()
        self.t_trigger = None
        self.done = False
        self.land_pub = {ns: self.create_publisher(Empty, f'/{ns}/land', 10) for ns in self.names}
        self.events = EventPub(self, '/swarm_guard/events')
        for ns in self.names:
            self.create_subscription(String, f'/{ns}/flight_mode', lambda m, k=ns: self._mode(k, m.data), 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'watching {self.names}: one drone down after take-off -> land all, end mission')
        self._setup_contacts()

    def _setup_contacts(self):
        dp = self.declare_parameter
        self.coll_on = bool(dp('collision_check', True).value)
        frame = str(dp('marker_frame', 'arena').value)
        suffix = str(dp('marker_suffix', 'whycon/markers').value)
        r_xy, dz = float(dp('collision_r_xy', 0.15).value), float(dp('collision_dz', 0.10).value)
        near = float(dp('near_miss_r_xy', 0.232).value)
        self.marker_timeout = float(dp('marker_timeout', 0.3).value)
        if frame not in VERTICAL_AXIS:
            raise SystemExit(f"swarm_guard: marker_frame must be one of {list(VERTICAL_AXIS)}, got '{frame}'")
        self.vaxis = VERTICAL_AXIS[frame]
        self.marker = {ns: None for ns in self.names}
        self.hits, self.near = ContactLog(r_xy, dz), ContactLog(near, dz)
        if not self.coll_on or len(self.names) < 2:
            return
        for ns in self.names:
            self.create_subscription(MarkerArray, f'/{ns}/{suffix}', lambda m, k=ns: self._marker(k, m), 10)
        self.create_timer(0.05, self._contacts)
        self.get_logger().info(f'contact check on /<drone>/{suffix} ({frame} frame): COLLISION under '
                               f'{100 * r_xy:.0f} cm horizontal and {100 * dz:.0f} cm vertical, near miss under '
                               f'{100 * near:.1f} cm')

    def _marker(self, ns, msg):
        if msg.markers:
            p = msg.markers[0].position.position
            self.marker[ns] = (self.now(), (p.x, p.y, p.z))

    def _contacts(self):
        now = self.now()
        up = {ns for ns, m in self.modes.items() if m in AIRBORNE + ('LAND',)}
        if not up:
            return
        pos = {ns: (v[1] if v is not None and now - v[0] < self.marker_timeout else None)
               for ns, v in self.marker.items()}
        gaps = {pair: g for pair, g in pair_gaps(pos, self.vaxis).items() if up & set(pair)}
        for (a, b), h, v in self.hits.update(gaps):
            msg = (f'{a}-{b}: markers {100 * h:.1f} cm apart horizontally, {100 * v:.1f} cm vertically '
                   f'({self.modes[a]} / {self.modes[b]})')
            self.get_logger().error(f'COLLISION {msg}')
            self.events('collision', msg)
        for (a, b), h, v in self.near.update(gaps):
            if (a, b) not in self.hits.inside:
                msg = f'{a}-{b}: {100 * h:.1f} cm horizontally, {100 * v:.1f} cm vertically'
                self.get_logger().warn(f'near miss {msg}')
                self.events('near_miss', msg)

    def contact_summary(self):
        if not self.coll_on or len(self.names) < 2:
            return
        if not self.near.closest:
            self.get_logger().info('contacts: no pair came within the vertical gap of each other')
            return
        tag = lambda pair: f' ({self.hits.count[pair]} COLLISION)' if self.hits.count.get(pair) else ''  # noqa: E731
        parts = [f'{a}-{b} {100 * h:.1f} cm{tag((a, b))}' for (a, b), (h, _) in sorted(self.near.closest.items())]
        n = sum(self.hits.count.values())
        (self.get_logger().error if n else self.get_logger().info)(
            f'contacts: {n} collision(s); closest horizontal approach per pair: {", ".join(parts)}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _mode(self, ns, mode):
        if mode in AIRBORNE:
            self.flown.add(ns)
        self.modes[ns] = mode

    def tick(self):
        if self.done:
            return
        now = self.now()
        if self.t_trigger is None:
            ns = first_down(self.modes, self.flown)
            if ns is None:
                return
            self.t_trigger = now
            flying = [k for k, m in self.modes.items() if m in AIRBORNE]
            log = self.get_logger().warn if flying else self.get_logger().info
            self.events('land_all', f'{ns} is {self.modes[ns]}' + (f', still flying: {flying}' if flying else ''))
            log(f'{ns} is {self.modes[ns]}: landing every drone'
                + (f' ({", ".join(flying)} still flying)' if flying else ''))
        if now - self.t_trigger < self.repeat_s:
            for p in self.land_pub.values():
                p.publish(Empty())
        all_down = all(m in ('LANDED', 'WAIT_LOCK') for m in self.modes.values())
        if all_down or now - self.t_trigger > self.down_timeout:
            self.events('mission_over', 'every drone down' if all_down else f'timeout, modes {self.modes}')
            self.contact_summary()
            self.get_logger().info('every drone down: mission over' if all_down else
                                   f'not every drone reported down after {self.down_timeout:g} s: {self.modes}')
            self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = SwarmGuard()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
