#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from whycode_interfaces.msg import MarkerArray

from drona_controller.estimation.multi_drone_association import associate_detections


def _quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


class DroneAssociation(Node):

    def __init__(self):
        super().__init__('drone_association')
        defaults = {
            'drone_namespaces': ['pluto_1', 'pluto_2', 'pluto_3', 'pluto_4'],
            'whycon_topic': '/whycode_node/markers',
            'output_suffix': 'whycon/markers',
            'camera_height': 3.0,
            'camera_x': 0.0,
            'camera_y': 0.0,
            'marker_z_offset': 0.0258,
            'gate_threshold': 16.27,
            'assoc_std_xy': 0.05,
            'assoc_std_z': 0.10,
            'state_timeout': 0.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        self.namespaces = [str(ns).strip('/') for ns in p('drone_namespaces')]
        if not self.namespaces or len(set(self.namespaces)) != len(self.namespaces):
            raise ValueError('drone_namespaces must be non-empty and unique')
        self.camera_height = float(p('camera_height'))
        self.camera_x = float(p('camera_x'))
        self.camera_y = float(p('camera_y'))
        self.marker_z_offset = float(p('marker_z_offset'))
        self.gate_threshold = float(p('gate_threshold'))
        self.meas_var = np.square([float(p('assoc_std_xy'))] * 2 + [float(p('assoc_std_z'))])
        self.state_timeout = float(p('state_timeout'))

        self._states = {}
        self._pubs = {}
        self._counts = {ns: 0 for ns in self.namespaces}
        self._frames = 0
        suffix = str(p('output_suffix')).strip('/')
        for ns in self.namespaces:
            self.create_subscription(
                Odometry, f'/{ns}/state_estimate',
                lambda msg, key=ns: self._on_state(key, msg), 10)
            self._pubs[ns] = self.create_publisher(MarkerArray, f'/{ns}/{suffix}', 10)
        self.create_subscription(
            MarkerArray, p('whycon_topic'), self._on_markers, qos_profile_sensor_data)
        self.create_timer(5.0, self._report)
        self.get_logger().info(
            f'Associating {p("whycon_topic")} -> /<ns>/{suffix} for {self.namespaces}')

    def _on_state(self, ns, msg):
        pose = msg.pose.pose
        cov = np.asarray(msg.pose.covariance, dtype=float).reshape(6, 6)[:3, :3]
        offset = _quat_to_matrix(pose.orientation) @ np.array([0.0, 0.0, self.marker_z_offset])
        self._states[ns] = (
            Time.from_msg(msg.header.stamp).nanoseconds * 1e-9,
            np.array([pose.position.x, pose.position.y, pose.position.z]),
            np.array([msg.twist.twist.linear.x, msg.twist.twist.linear.y,
                      msg.twist.twist.linear.z]),
            cov,
            offset,
        )

    def _marker_world(self, marker):
        pt = marker.position.position
        return [self.camera_x + pt.z, self.camera_y + pt.y, self.camera_height - pt.x]

    def _on_markers(self, msg):
        if not msg.markers:
            return
        self._frames += 1
        t_frame = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9
        detections = [self._marker_world(m) for m in msg.markers]

        active, predictions, covariances = [], [], []
        for ns in self.namespaces:
            state = self._states.get(ns)
            if state is None:
                continue
            t, pos, vel, cov, offset = state
            dt = t_frame - t
            if abs(dt) > self.state_timeout:
                continue
            active.append(ns)
            predictions.append(pos + vel * dt + offset)
            covariances.append(cov)
        if not active:
            return

        try:
            assignment = associate_detections(
                predictions, covariances, detections, self.meas_var, self.gate_threshold)
        except ValueError as exc:
            self.get_logger().warn(f'Association skipped: {exc}', throttle_duration_sec=2.0)
            return

        for ns, index in zip(active, assignment):
            if index is None:
                continue
            out = MarkerArray()
            out.header = msg.header
            out.markers = [msg.markers[index]]
            self._pubs[ns].publish(out)
            self._counts[ns] += 1

    def _report(self):
        counts = ' '.join(f'{ns}={n}' for ns, n in self._counts.items())
        self.get_logger().info(f'frames={self._frames} matched: {counts}')


def main(args=None):
    rclpy.init(args=args)
    node = DroneAssociation()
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
