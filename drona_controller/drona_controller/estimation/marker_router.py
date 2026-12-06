#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from whycode_interfaces.msg import MarkerArray


def route(markers, id_to_ns):
    hits = {}
    unknown = 0
    for mk in markers:
        ns = id_to_ns.get(int(mk.id))
        if ns is None:
            unknown += 1
        else:
            hits.setdefault(ns, []).append(mk)
    out = {ns: m[0] for ns, m in hits.items() if len(m) == 1}
    return out, sum(1 for m in hits.values() if len(m) > 1), unknown


class MarkerRouter(Node):
    def __init__(self):
        super().__init__('marker_router')
        names = [str(s).strip('/') for s in self.declare_parameter('drone_namespaces', ['']).value if s]
        ids = [int(i) for i in self.declare_parameter('marker_ids', [0]).value]
        in_topic = self.declare_parameter('input_topic', '/whycode_node/markers_arena').value
        suffix = self.declare_parameter('output_suffix', 'whycon/markers').value
        if not names or len(ids) != len(names) or len(set(ids)) != len(ids) or min(ids) < 1:
            raise SystemExit(f'marker_router: need one unique ID >= 1 per drone, got {names} / {ids}')
        self.id_to_ns = dict(zip(ids, names))
        self.pubs = {n: self.create_publisher(MarkerArray, f'/{n}/{suffix}', 10) for n in names}
        self.frames = 0
        self.seen = {n: 0 for n in names}
        self.dups = self.unknown = 0
        self.create_subscription(MarkerArray, in_topic, self.cb, qos_profile_sensor_data)
        self.in_topic = in_topic
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'{in_topic} -> /<drone>/{suffix} by ID: '
                               + ', '.join(f'ID {i} -> {n}' for i, n in sorted(self.id_to_ns.items())))

    def cb(self, msg):
        self.frames += 1
        out, dups, unknown = route(msg.markers, self.id_to_ns)
        self.dups += dups
        self.unknown += unknown
        for ns, mk in out.items():
            m = MarkerArray()
            m.header = msg.header
            m.markers = [mk]
            self.pubs[ns].publish(m)
            self.seen[ns] += 1

    def report(self):
        if not self.frames:
            self.get_logger().warn(f'no camera frames in 5 s ({self.in_topic})')
            return
        self.get_logger().info('own marker seen: ' + ', '.join(
            f'{n} {100 * c / self.frames:.0f}%' for n, c in self.seen.items())
            + f' of {self.frames} frames; dropped: ID seen twice {self.dups}, ID 0 / not flown {self.unknown}')
        self.frames, self.dups, self.unknown = 0, 0, 0
        self.seen = {n: 0 for n in self.seen}


def main(args=None):
    rclpy.init(args=args)
    node = MarkerRouter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
