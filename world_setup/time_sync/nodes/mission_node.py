#!/usr/bin/env python3
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, Transform, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Empty, Float64MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

from magis_ros_controller import magis_model as mm
from magis_ros_controller.sync import (
    DelayCompConfig,
    RTTDelayEstimator,
    TCPFConfig,
    TrajectorySyncEngine,
    VerticalSineTrajectory,
)

DEFAULT_WAYPOINTS = [0.0, 0.0, 0.8,
                     0.4, 0.0, 0.8,
                     0.4, 0.6, 1.0,
                     -0.4, 0.6, 0.8,
                     -0.4, -0.6, 0.8,
                     0.0, 0.0, 0.6]

DEFAULTS = {
    'pattern': 'waypoints',
    'rate_hz': 25.0,
    'speed': 0.25,
    'tolerance': 0.08,
    'hold_time': 3.0,
    'land_at_end': True,
    'x_limit': 0.75,
    'y_limit': 1.4,
    'min_z': 0.3,
    'max_z': 1.5,
    'waypoints': DEFAULT_WAYPOINTS,
    'sine.center': [0.0, 0.0, 1.0],
    'sine.amplitude': 0.20,
    'sine.frequency': 0.12,
    'sine.cycles': 5.0,
    'sine.ramp_cycles': 1.0,
    'sine.max_speed': 0.30,
    'sine.max_accel': 1.0,
    'sine.use_trajectory_ref': True,
    'sine.firmware_margin': 0.6,
    'sync.enabled': True,
    'sync.b': 2.5,
    'sync.d': 1.2,
    'sync.gamma_dot_min': 0.2,
    'sync.gamma_dot_max': 1.25,
    'sync.gamma_ddot_max': 2.5,
    'sync.tangent_eps': 0.05,
    'sync.vel_weight': 0.25,
    'sync.l_act_s': 0.04,
    'sync.beta_up': 0.25,
    'sync.beta_down': 0.08,
    'sync.tau_max_s': 0.09,
}

FIRMWARE_PARAMS = {
    'max_climb': 0.4,
    'max_descent': 0.3,
}

Z = 2


def firmware_limits(margin, max_climb, max_descent):
    return (margin * min(max_climb, max_descent),
            margin * mm.ALT_STICK_ACCEL_CMSS / 100.0)


def _smoothstep(tau):
    tau = min(max(tau, 0.0), 1.0)
    return 3 * tau * tau - 2 * tau ** 3, 6 * tau * (1 - tau), 6 - 12 * tau


class SineMotion:

    def __init__(self, center, amplitude, frequency, cycles, ramp_cycles):
        if len(center) != 3:
            raise ValueError('sine.center must be [x, y, z]')
        if amplitude <= 0.0 or frequency <= 0.0:
            raise ValueError('sine.amplitude and sine.frequency must be > 0')
        if cycles < 0.0 or ramp_cycles < 0.0:
            raise ValueError('sine.cycles and sine.ramp_cycles must be >= 0')
        self.center = [float(c) for c in center]
        self.A = float(amplitude)
        self.f = float(frequency)
        self.w = 2.0 * math.pi * self.f
        self.t_ramp = float(ramp_cycles) / self.f
        self.continuous = cycles == 0.0
        self.duration = math.inf if self.continuous else \
            (2.0 * float(ramp_cycles) + float(cycles)) / self.f

    def envelope(self, t):
        if self.t_ramp <= 0.0:
            return 1.0, 0.0, 0.0
        if t < self.t_ramp:
            e, de, dde = _smoothstep(t / self.t_ramp)
            return e, de / self.t_ramp, dde / self.t_ramp ** 2
        if not self.continuous and t > self.duration - self.t_ramp:
            e, de, dde = _smoothstep((self.duration - t) / self.t_ramp)
            return e, -de / self.t_ramp, dde / self.t_ramp ** 2
        return 1.0, 0.0, 0.0

    def sample(self, t):
        t = min(max(t, 0.0), self.duration)
        e, de, dde = self.envelope(t)
        s, c = math.sin(self.w * t), math.cos(self.w * t)
        p = self.A * e * s
        v = self.A * (de * s + e * self.w * c)
        a = self.A * (dde * s + 2.0 * de * self.w * c - e * self.w ** 2 * s)
        pos, vel, acc = list(self.center), [0.0] * 3, [0.0] * 3
        pos[Z] += p
        vel[Z] = v
        acc[Z] = a
        return pos, vel, acc

    def finished(self, t):
        return t >= self.duration

    def peaks(self, n=4000):
        span = self.duration if not self.continuous else self.t_ramp + 2.0 / self.f
        vmax = amax = 0.0
        for k in range(n + 1):
            _, v, a = self.sample(span * k / n)
            vmax, amax = max(vmax, abs(v[Z])), max(amax, abs(a[Z]))
        return vmax, amax


class MissionNode(Node):
    def __init__(self):
        super().__init__('pluto_mission')
        self.declare_parameter('drone_ns', 'pluto_1')
        for k, v in FIRMWARE_PARAMS.items():
            self.declare_parameter(k, v)
        for k, v in DEFAULTS.items():
            self.declare_parameter(f'mission.{k}', v)
        g = lambda k: self.get_parameter(f'mission.{k}').value  # noqa: E731

        ns = self.get_parameter('drone_ns').value.strip('/')
        self.pattern = str(g('pattern')).strip().lower()
        self.xl, self.yl = float(g('x_limit')), float(g('y_limit'))
        self.zmin, self.zmax = float(g('min_z')), float(g('max_z'))
        self.speed = float(g('speed'))
        self.tol = float(g('tolerance'))
        self.hold_time = float(g('hold_time'))
        self.land_at_end = bool(g('land_at_end'))
        self.dt = 1.0 / float(g('rate_hz'))

        self.sine = None
        if self.pattern == 'waypoints':
            self.waypoints = self._load_waypoints(list(g('waypoints')))
        elif self.pattern == 'sine':
            self.sine = self._load_sine(g)
            self.use_traj_ref = bool(g('sine.use_trajectory_ref'))
            self.waypoints = [tuple(self.sine.center)]
        else:
            raise ValueError(f"mission.pattern must be 'waypoints' or 'sine', got '{self.pattern}'")

        self.pos = None
        self.vel = (0.0, 0.0, 0.0)
        self.mode = None
        self.fs_state = None
        self.sp = None
        self.idx = 0
        self.arrived_at = None
        self.sine_t0 = None
        self.sine_done = False
        self.paused = False
        self.done = False
        self.last_rtt_ms = float('nan')

        self.sync_enabled = bool(g('sync.enabled'))
        fw_v, _ = firmware_limits(
            float(g('sine.firmware_margin')),
            float(self.get_parameter('max_climb').value),
            float(self.get_parameter('max_descent').value),
        )
        self.sync_engine = TrajectorySyncEngine(
            1,
            TCPFConfig(
                a=0.0,
                b=float(g('sync.b')),
                d=float(g('sync.d')),
                gamma_dot_min=float(g('sync.gamma_dot_min')),
                gamma_dot_max=float(g('sync.gamma_dot_max')),
                gamma_ddot_max=float(g('sync.gamma_ddot_max')),
                tangent_eps=float(g('sync.tangent_eps')),
                vel_weight=float(g('sync.vel_weight')),
                max_z_speed=fw_v,
            ),
        )
        self.delay_est = RTTDelayEstimator(
            DelayCompConfig(
                l_act_s=float(g('sync.l_act_s')),
                beta_up=float(g('sync.beta_up')),
                beta_down=float(g('sync.beta_down')),
                tau_max_s=float(g('sync.tau_max_s')),
            )
        )
        self.sine_traj = (
            VerticalSineTrajectory(
                self.sine.center, self.sine.A, self.sine.f,
                cycles=0.0 if self.sine.continuous else float(g('sine.cycles')),
                ramp_cycles=float(g('sine.ramp_cycles')),
            )
            if self.sine is not None else None
        )

        self.create_subscription(Odometry, f'/{ns}/state_estimate', self.odom_cb, 10)
        self.create_subscription(String, f'/{ns}/flight_mode', self.mode_cb, 10)
        self.create_subscription(String, f'/{ns}/failsafe/state', self.fs_cb, 10)
        self.create_subscription(Float64MultiArray, f'/{ns}/msp_stats', self.stats_cb, 10)
        self.sp_pub = self.create_publisher(PoseStamped, f'/{ns}/setpoint', 10)
        self.traj_pub = self.create_publisher(
            MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref', 10)
        self.sync_pub = self.create_publisher(Float64MultiArray, f'/{ns}/sync_state', 10)
        self.land_pub = self.create_publisher(Empty, f'/{ns}/land', 10)
        self.create_timer(self.dt, self.step)
        if self.sine:
            s = self.sine
            self.get_logger().info(
                f'Vertical sine for /{ns}: z {s.center[Z] - s.A:.2f}..{s.center[Z] + s.A:.2f} m '
                f'(up first) at x {s.center[0]:.2f}, y {s.center[1]:.2f}, '
                f'f {s.f:.3f} Hz, peak vz {self.sine_vmax:.2f} m/s, peak az {self.sine_amax:.2f} '
                f'm/s^2, ' + ('until landed' if s.continuous else f'{s.duration:.0f} s'))
        else:
            self.get_logger().info(f'Mission with {len(self.waypoints)} waypoints for /{ns}')

    def _clip(self, x, y, z):
        return (max(-self.xl, min(self.xl, x)), max(-self.yl, min(self.yl, y)),
                max(self.zmin, min(self.zmax, z)))

    def _load_waypoints(self, flat):
        if len(flat) % 3 != 0 or not flat:
            raise ValueError('mission.waypoints must be a flat list of x,y,z triples')
        out = []
        for i in range(0, len(flat), 3):
            x, y, z = (float(v) for v in flat[i:i + 3])
            c = self._clip(x, y, z)
            if c != (x, y, z):
                self.get_logger().warn(f'waypoint ({x},{y},{z}) clipped to {c}')
            out.append(c)
        return out

    def _load_sine(self, g):
        s = SineMotion(list(g('sine.center')), float(g('sine.amplitude')),
                       float(g('sine.frequency')), float(g('sine.cycles')),
                       float(g('sine.ramp_cycles')))
        lo, hi = list(s.center), list(s.center)
        lo[Z] -= s.A
        hi[Z] += s.A
        for p in (lo, hi):
            if tuple(p) != self._clip(*p):
                raise ValueError(
                    f'sine reaches {p}, outside |x|<={self.xl}, |y|<={self.yl}, '
                    f'{self.zmin}<=z<={self.zmax}: reduce mission.sine.amplitude or move '
                    'the centre')
        self.sine_vmax, self.sine_amax = s.peaks()
        fw = lambda k: float(self.get_parameter(k).value)  # noqa: E731
        fw_v, fw_a = firmware_limits(float(g('sine.firmware_margin')), fw('max_climb'),
                                     fw('max_descent'))
        for name, peak, cap, fw_cap, unit in (
                ('speed', self.sine_vmax, float(g('sine.max_speed')), fw_v, 'm/s'),
                ('accel', self.sine_amax, float(g('sine.max_accel')), fw_a, 'm/s^2')):
            if peak > cap:
                raise ValueError(f'sine peak {name} {peak:.2f} {unit} > sine.max_{name} {cap}: '
                                 'lower the amplitude or frequency (or ramp more slowly)')
            if peak > fw_cap:
                raise ValueError(
                    f'sine peak vertical {name} {peak:.2f} {unit} > {fw_cap:.2f} {unit} that '
                    'MagisV2 ALT_HOLD can follow (firmware limit x sine.firmware_margin): lower '
                    'the amplitude or frequency')
        return s

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        self.pos = (p.x, p.y, p.z)
        self.vel = (v.x, v.y, v.z)

    def stats_cb(self, msg):
        if msg.data:
            self.last_rtt_ms = float(msg.data[0])
            if self.sync_enabled:
                self.delay_est.update(self.last_rtt_ms)

    def mode_cb(self, msg):
        if msg.data != self.mode:
            self.get_logger().info(f'flight_mode: {msg.data}')
        self.mode = msg.data

    def fs_cb(self, msg):
        self.fs_state = msg.data

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_sp(self, vel=None, acc=None):
        stamp = self.get_clock().now().to_msg()
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = self.sp
        msg.pose.orientation.w = 1.0
        self.sp_pub.publish(msg)
        if vel is None:
            return
        ref = MultiDOFJointTrajectoryPoint()
        tf = Transform()
        tf.translation.x, tf.translation.y, tf.translation.z = self.sp
        tf.rotation.w = 1.0
        tw_v, tw_a = Twist(), Twist()
        tw_v.linear.x, tw_v.linear.y, tw_v.linear.z = vel
        tw_a.linear.x, tw_a.linear.y, tw_a.linear.z = acc
        ref.transforms, ref.velocities, ref.accelerations = [tf], [tw_v], [tw_a]
        self.traj_pub.publish(ref)

    def finish(self):
        self.get_logger().info('Mission complete')
        if self.land_at_end:
            self.land_pub.publish(Empty())
            self.get_logger().info('Landing')
        self.done = True

    def step(self):
        if self.done or self.pos is None:
            return
        if self.mode not in ('HOLD',) and self.sp is None:
            return
        if self.mode in ('LAND', 'LANDED'):
            self.get_logger().error(f'Stabilizer is in {self.mode}; aborting mission')
            self.done = True
            return
        if self.fs_state in ('land', 'estop'):
            self.get_logger().error(f'Failsafe says {self.fs_state}; aborting mission')
            self.done = True
            return
        if self.fs_state == 'hold':
            if not self.paused:
                self.paused = True
                self.get_logger().warn('Failsafe HOLD: mission paused')
            return
        if self.paused:
            self.paused = False
            self.sp = list(self.pos)
            self.arrived_at = None
            if self.sine_t0 is not None:
                self.sine_t0 = None
                self.get_logger().warn('Failsafe released: back to the sine centre, restarting')
            else:
                self.get_logger().info('Failsafe released: mission resumed')
        if self.sp is None:
            self.sp = list(self.pos)

        if self.sine_t0 is not None:
            self.sine_step()
        else:
            self.waypoint_step()

    def sine_step(self):
        if self.sync_enabled and self.sine_traj is not None:
            cmd = self.sync_engine.step(
                self.dt,
                self.sine_traj,
                [self.pos],
                velocities=[self.vel],
                tau_leads=[self.delay_est.tau_s],
            )[0]
            self.sp = [float(cmd.pos[0]), float(cmd.pos[1]), float(cmd.pos[2])]
            vel = [float(cmd.vel[0]), float(cmd.vel[1]), float(cmd.vel[2])]
            acc = [float(cmd.acc[0]), float(cmd.acc[1]), float(cmd.acc[2])]
            self.sync_pub.publish(Float64MultiArray(data=[
                float(cmd.gamma), float(cmd.gamma_dot), float(cmd.gamma_ddot),
                float(cmd.alpha_bar), float(cmd.tau_s), float(self.last_rtt_ms),
            ]))
            if self.use_traj_ref:
                self.publish_sp(vel, acc)
            else:
                self.publish_sp()
            if self.sine_traj.finished(cmd.gamma):
                self.sine_t0 = None
                self.sine_done = True
                self.sp = list(self.sine.center)
                self.get_logger().info(f'Sine finished (gamma={cmd.gamma:.1f} s); holding at the centre')
            return

        t = self.now() - self.sine_t0
        pos, vel, acc = self.sine.sample(t)
        self.sp = pos
        if self.use_traj_ref:
            self.publish_sp(vel, acc)
        else:
            self.publish_sp()
        if self.sine.finished(t):
            self.sine_t0 = None
            self.sine_done = True
            self.sp = list(self.sine.center)
            self.get_logger().info(f'Sine finished ({t:.1f} s); holding at the centre')

    def waypoint_step(self):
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
                if self.sine is not None:
                    if self.sine_done:
                        self.finish()
                    else:
                        self.sine_t0 = self.now()
                        self.sync_engine.reset(0.0)
                        self.get_logger().info('Sine started')
                    return
                self.idx += 1
                if self.idx >= len(self.waypoints):
                    self.finish()
                else:
                    self.get_logger().info(f'-> WP{self.idx} {self.waypoints[self.idx]}')
        elif self.arrived_at is not None and err > 2 * self.tol:
            self.arrived_at = None


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
