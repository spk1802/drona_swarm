#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Empty, String

DEFAULT_WAYPOINTS = [0.0, 0.0, 0.8,
                     0.4, 0.0, 0.8,
                     0.4, 0.6, 1.0,
                     -0.4, 0.6, 0.8,
                     -0.4, -0.6, 0.8,
                     0.0, 0.0, 0.6]


class MissionNode(Node):
    def __init__(self):
        super().__init__('pluto_mission')
        self.declare_parameter('drone_ns', 'pluto_1')
        self.declare_parameter('waypoints', DEFAULT_WAYPOINTS)
        self.declare_parameter('speed', 0.25)
        self.declare_parameter('tolerance', 0.08)
        self.declare_parameter('hold_time', 3.0)
        self.declare_parameter('land_at_end', True)
        self.declare_parameter('x_limit', 0.75)
        self.declare_parameter('y_limit', 1.4)

        ns = self.get_parameter('drone_ns').value.strip('/')
        flat = list(self.get_parameter('waypoints').value)
        if len(flat) % 3 != 0 or not flat:
            raise ValueError('waypoints must be a flat list of x,y,z triples')
        xl = self.get_parameter('x_limit').value
        yl = self.get_parameter('y_limit').value
        self.waypoints = []
        for i in range(0, len(flat), 3):
            x, y, z = flat[i:i + 3]
            cx, cy = max(-xl, min(xl, x)), max(-yl, min(yl, y))
            if (cx, cy) != (x, y):
                self.get_logger().warn(f'waypoint ({x},{y}) clipped to camera view ({cx},{cy})')
            self.waypoints.append((cx, cy, z))
        self.speed = float(self.get_parameter('speed').value)
        self.tol = float(self.get_parameter('tolerance').value)
        self.hold_time = float(self.get_parameter('hold_time').value)
        self.land_at_end = bool(self.get_parameter('land_at_end').value)

        self.pos = None
        self.mode = None
        self.sp = None
        self.idx = 0
        self.arrived_at = None
        self.done = False

        self.create_subscription(Odometry, f'/{ns}/state_estimate', self.odom_cb, 10)
        self.create_subscription(String, f'/{ns}/flight_mode', self.mode_cb, 10)
        self.sp_pub = self.create_publisher(PoseStamped, f'/{ns}/setpoint', 10)
        self.land_pub = self.create_publisher(Empty, f'/{ns}/land', 10)
        self.dt = 0.05
        self.create_timer(self.dt, self.step)
        self.get_logger().info(f'Mission with {len(self.waypoints)} waypoints for /{ns}')

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.pos = (p.x, p.y, p.z)

    def mode_cb(self, msg):
        if msg.data != self.mode:
            self.get_logger().info(f'flight_mode: {msg.data}')
        self.mode = msg.data

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_sp(self):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.sp
        msg.pose.orientation.w = 1.0
        self.sp_pub.publish(msg)

    def step(self):
        if self.done or self.pos is None:
            return
        if self.mode not in ('HOLD',) and self.sp is None:
            return
        if self.mode in ('LAND', 'LANDED'):
            self.get_logger().error(f'Stabilizer is in {self.mode}; aborting mission')
            self.done = True
            return
        if self.sp is None:
            self.sp = list(self.pos)

        goal = self.waypoints[self.idx]
        d = [g - s for g, s in zip(goal, self.sp)]
        dist = math.sqrt(sum(v * v for v in d))
        stepl = self.speed * self.dt
        self.sp = list(goal) if dist <= stepl else [s + v / dist * stepl for s, v in zip(self.sp, d)]
        self.publish_sp()

        err = math.sqrt(sum((g - p) ** 2 for g, p in zip(goal, self.pos)))
        if self.sp == list(goal) and err < self.tol:
            if self.arrived_at is None:
                self.arrived_at = self.now()
                self.get_logger().info(
                    f'Reached WP{self.idx} {goal} (err {err * 100:.1f} cm), holding {self.hold_time}s')
            elif self.now() - self.arrived_at >= self.hold_time:
                self.arrived_at = None
                self.idx += 1
                if self.idx >= len(self.waypoints):
                    self.get_logger().info('Mission complete')
                    if self.land_at_end:
                        self.land_pub.publish(Empty())
                        self.get_logger().info('Landing')
                    self.done = True
                else:
                    self.get_logger().info(f'-> WP{self.idx} {self.waypoints[self.idx]}')
        elif self.arrived_at is not None and err > 2 * self.tol:
            self.arrived_at = None


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
