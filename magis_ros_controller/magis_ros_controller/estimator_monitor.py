#!/usr/bin/env python3
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EstimatorMonitor(Node):
    def __init__(self):
        super().__init__('estimator_monitor')
        self.declare_parameter('drone_ns', 'pluto_1')
        self.declare_parameter('report_period', 2.0)
        ns = self.get_parameter('drone_ns').value.strip('/')
        self.truth = None
        self.pos_err, self.vel_err, self.yaw_err = [], [], []
        self.create_subscription(Odometry, f'/{ns}/ground_truth/odom', self.truth_cb, 10)
        self.create_subscription(Odometry, f'/{ns}/state_estimate', self.est_cb, 10)
        self.err_pub = self.create_publisher(Vector3Stamped, f'/{ns}/state_estimate/error', 10)
        self.create_timer(float(self.get_parameter('report_period').value), self.report)

    def truth_cb(self, msg):
        self.truth = msg

    def est_cb(self, est):
        if self.truth is None:
            return
        tp, ep = self.truth.pose.pose.position, est.pose.pose.position
        tv = self.truth.twist.twist.linear
        y = yaw_of(self.truth.pose.pose.orientation)
        tvx = math.cos(y) * tv.x - math.sin(y) * tv.y
        tvy = math.sin(y) * tv.x + math.cos(y) * tv.y
        ev = est.twist.twist.linear
        e = np.array([ep.x - tp.x, ep.y - tp.y, ep.z - tp.z])
        self.pos_err.append(e)
        self.vel_err.append(np.array([ev.x - tvx, ev.y - tvy, ev.z - tv.z]))
        dyaw = yaw_of(est.pose.pose.orientation) - y
        self.yaw_err.append(math.degrees(math.atan2(math.sin(dyaw), math.cos(dyaw))))
        out = Vector3Stamped()
        out.header = est.header
        out.vector.x, out.vector.y, out.vector.z = map(float, e)
        self.err_pub.publish(out)

    def report(self):
        if not self.pos_err:
            self.get_logger().info('waiting for /state_estimate and /ground_truth/odom ...')
            return
        p, v = np.array(self.pos_err), np.array(self.vel_err)
        rmse = np.sqrt((p ** 2).mean(axis=0))
        vr = np.sqrt((v ** 2).mean(axis=0))
        self.get_logger().info(
            f'pos RMSE x={rmse[0] * 100:4.1f} y={rmse[1] * 100:4.1f} z={rmse[2] * 100:4.1f} cm '
            f'(max {np.abs(p).max() * 100:4.1f}) | vel RMSE {vr[0]:.2f} {vr[1]:.2f} {vr[2]:.2f} m/s '
            f'| yaw err {np.mean(np.abs(self.yaw_err)):.1f} deg')
        self.pos_err.clear()
        self.vel_err.clear()
        self.yaw_err.clear()


def main(args=None):
    rclpy.init(args=args)
    node = EstimatorMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
