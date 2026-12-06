#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from whycode_interfaces.msg import MarkerArray


class MarkerIdRouter(Node):

    def __init__(self):
        super().__init__('marker_id_router')
        self.declare_parameter('drone_namespaces', ['pluto_1', 'pluto_2'])
        self.declare_parameter('marker_ids', [0])
        self.declare_parameter('input_topic', '/whycode_node/markers_arena')
        self.declare_parameter('output_suffix', 'whycon/markers')
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        namespaces = [str(ns).strip('/') for ns in p('drone_namespaces')]
        ids = [int(i) for i in p('marker_ids') if int(i) > 0]
        if not ids:
            ids = list(range(1, len(namespaces) + 1))
        if len(ids) != len(namespaces) or len(set(ids)) != len(ids):
            raise ValueError(f'marker_ids {ids} must be unique, one per drone {namespaces}')
        suffix = str(p('output_suffix')).strip('/')
        self.id_to_ns = dict(zip(ids, namespaces))
        self.pubs = {ns: self.create_publisher(MarkerArray, f'/{ns}/{suffix}', 10)
                     for ns in namespaces}
        self.counts = {ns: 0 for ns in namespaces}
        self.dropped = 0
        self.create_subscription(MarkerArray, p('input_topic'), self.cb, qos_profile_sensor_data)
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f'Routing {p("input_topic")} by ID -> ' +
            ', '.join(f'ID {i}: /{ns}/{suffix}' for i, ns in self.id_to_ns.items()))

    def cb(self, msg):
        per_ns = {}
        for mk in msg.markers:
            ns = self.id_to_ns.get(int(mk.id))
            if ns is None:
                self.dropped += 1
                continue
            per_ns.setdefault(ns, []).append(mk)
        for ns, markers in per_ns.items():
            out = MarkerArray()
            out.header = msg.header
            out.markers = markers
            self.pubs[ns].publish(out)
            self.counts[ns] += 1

    def report(self):
        self.get_logger().info(
            'frames routed (5 s): ' + ', '.join(f'{ns}={c}' for ns, c in self.counts.items()) +
            f', unknown-ID detections dropped={self.dropped}')
        self.counts = {ns: 0 for ns in self.counts}
        self.dropped = 0


def main(args=None):
    rclpy.init(args=args)
    node = MarkerIdRouter()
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
