#!/usr/bin/env python3
from __future__ import annotations

import json
import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Transform, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, Float64MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

from magis_ros_controller import magis_model as mm
from magis_ros_controller.sync import (
    DelayCompConfig,
    RTTDelayEstimator,
    TCPFConfig,
    TrajectorySyncEngine,
    build_formation_trajectories,
    make_adjacency,
)


def firmware_limits(margin, max_climb, max_descent):
    return (margin * min(max_climb, max_descent),
            margin * mm.ALT_STICK_ACCEL_CMSS / 100.0)


def clamp_fov_command(pos, vel, acc, limit):
    pos = np.array(pos, dtype=float)
    vel = np.array(vel, dtype=float)
    acc = np.array(acc, dtype=float)
    if limit is None:
        return pos, vel, acc
    for ax, (lo, hi) in enumerate(((limit[0], limit[1]), (limit[2], limit[3]))):
        if pos[ax] < lo or pos[ax] > hi:
            pos[ax] = min(max(pos[ax], lo), hi)
            vel[ax] = acc[ax] = 0.0
    return pos, vel, acc


class _DroneSyncInput:

    def __init__(self, delay_cfg: DelayCompConfig):
        self.pos: Optional[np.ndarray] = None
        self.vel: Optional[np.ndarray] = None
        self.last_odom_t: Optional[float] = None
        self.mode: Optional[str] = None
        self.fs_state: Optional[str] = None
        self.excluded: bool = False
        self.view_limit: Optional[list[float]] = None
        self.view_limit_t: Optional[float] = None
        self.delay_est = RTTDelayEstimator(delay_cfg)
        self.last_rtt_ms = float('nan')


class SwarmSyncNode(Node):

    def __init__(self, **node_kwargs):
        super().__init__('swarm_sync_node', **node_kwargs)
        d = self.declare_parameter
        d('drone_namespaces', ['pluto_1'])
        d('rate_hz', 25.0)
        d('pattern', 'circle_wave')
        d('land_at_end', True)
        d('x_limit', 0.75)
        d('y_limit', 1.4)
        d('min_z', 0.3)
        d('max_z', 1.5)
        d('max_climb', 0.4)
        d('max_descent', 0.3)

        d('formation.center', [0.0, 0.0, 1.0])
        d('formation.spacing', 0.45)
        d('formation.axis', 'y')
        d('formation.radius', 0.45)
        d('formation.angular_speed', 0.0)
        d('formation.transition_s', 4.0)
        d('formation.respace_transition_s', 2.5)
        d('failsafe.min_active_drones', 2)
        d('failsafe.view_timeout_s', 0.5)

        d('wave.amplitude', 0.20)
        d('wave.frequency', 0.12)
        d('wave.cycles', 5.0)
        d('wave.ramp_cycles', 1.0)
        d('wave.phase_step_rad', math.pi / 2.0)
        d('wave.firmware_margin', 0.6)

        d('sync.a', 2.0)
        d('sync.b', 2.5)
        d('sync.d', 1.2)
        d('sync.gamma_dot_nom', 1.0)
        d('sync.gamma_dot_min', 0.2)
        d('sync.gamma_dot_max', 1.25)
        d('sync.gamma_ddot_max', 2.5)
        d('sync.tangent_eps', 0.05)
        d('sync.vel_weight', 0.25)
        d('sync.alpha_max', 1.0)
        d('sync.wrap_period', 0.0)
        d('sync.topology', 'complete')
        d('sync.odom_stale_s', 0.35)
        d('sync.degraded_pace', 0.75)

        d('latency.enabled', True)
        d('latency.l_act_s', 0.04)
        d('latency.beta_up', 0.25)
        d('latency.beta_down', 0.08)
        d('latency.tau_max_s', 0.09)
        d('latency.max_rtt_ms', 200.0)

        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.namespaces = [str(n).strip('/') for n in g('drone_namespaces') if str(n).strip('/')]
        if not self.namespaces:
            raise ValueError('drone_namespaces must not be empty')

        self.pattern = str(g('pattern')).strip().lower()
        if self.pattern not in ('line_wave', 'circle_wave', 'sine'):
            raise ValueError(f"pattern must be line_wave, circle_wave, or sine (got '{self.pattern}')")

        self.dt = 1.0 / float(g('rate_hz'))
        self.land_at_end = bool(g('land_at_end'))
        self.xl, self.yl = float(g('x_limit')), float(g('y_limit'))
        self.zmin, self.zmax = float(g('min_z')), float(g('max_z'))
        fw_v, _ = firmware_limits(
            float(g('wave.firmware_margin')),
            float(g('max_climb')),
            float(g('max_descent')),
        )

        self.tcpf_cfg = TCPFConfig(
            a=float(g('sync.a')),
            b=float(g('sync.b')),
            d=float(g('sync.d')),
            gamma_dot_nom=float(g('sync.gamma_dot_nom')),
            gamma_dot_min=float(g('sync.gamma_dot_min')),
            gamma_dot_max=float(g('sync.gamma_dot_max')),
            gamma_ddot_max=float(g('sync.gamma_ddot_max')),
            tangent_eps=float(g('sync.tangent_eps')),
            vel_weight=float(g('sync.vel_weight')),
            alpha_max=float(g('sync.alpha_max')),
            max_z_speed=fw_v,
            wrap_period=float(g('sync.wrap_period')),
        )
        self.odom_stale_s = float(g('sync.odom_stale_s'))
        self.degraded_pace = float(g('sync.degraded_pace'))
        self.respace_transition_s = float(g('formation.respace_transition_s'))
        self.min_active_drones = max(1, min(len(self.namespaces), int(g('failsafe.min_active_drones'))))
        self.view_timeout_s = float(g('failsafe.view_timeout_s'))
        self.base_adj = make_adjacency(len(self.namespaces), str(g('sync.topology')))
        self.latency_enabled = bool(g('latency.enabled'))
        delay_cfg = DelayCompConfig(
            l_act_s=float(g('latency.l_act_s')),
            beta_up=float(g('latency.beta_up')),
            beta_down=float(g('latency.beta_down')),
            tau_max_s=float(g('latency.tau_max_s')),
            max_rtt_ms=float(g('latency.max_rtt_ms')),
        )

        self.engine = TrajectorySyncEngine(
            len(self.namespaces), self.tcpf_cfg, adjacency=self.base_adj,
        )
        self.drones = {ns: _DroneSyncInput(delay_cfg) for ns in self.namespaces}
        self.active_indices: list[int] = list(range(len(self.namespaces)))
        self.pending_active_indices: Optional[list[int]] = None
        self.pending_respace_seq: Optional[int] = None
        self.last_respace_seq: Optional[int] = None
        self.trajectories = None
        self.started = False
        self.t0 = None
        self.paused = False
        self.done = False

        self.sp_pubs = {}
        self.traj_pubs = {}
        self.land_pubs = {}
        self.sync_pubs = {}
        for ns in self.namespaces:
            self.create_subscription(
                Odometry, f'/{ns}/state_estimate',
                lambda m, n=ns: self._on_odom(n, m), 10)
            self.create_subscription(
                String, f'/{ns}/flight_mode',
                lambda m, n=ns: self._on_mode(n, m), 10)
            self.create_subscription(
                String, f'/{ns}/failsafe/state',
                lambda m, n=ns: self._on_fs(n, m), 10)
            self.create_subscription(
                Float64MultiArray, f'/{ns}/failsafe/view_limit',
                lambda m, n=ns: self._on_view_limit(n, m), 10)
            self.create_subscription(
                Float64MultiArray, f'/{ns}/msp_stats',
                lambda m, n=ns: self._on_stats(n, m), 10)

            self.sp_pubs[ns] = self.create_publisher(PoseStamped, f'/{ns}/setpoint', 10)
            self.traj_pubs[ns] = self.create_publisher(
                MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref', 10)
            self.land_pubs[ns] = self.create_publisher(Empty, f'/{ns}/land', 10)
            self.sync_pubs[ns] = self.create_publisher(Float64MultiArray, f'/{ns}/sync_state', 10)

        self.create_subscription(String, '/failsafe/active_drones', self._on_active_drones, 10)
        self.swarm_status_pub = self.create_publisher(Float64MultiArray, '/swarm/sync_status', 10)
        self.create_timer(self.dt, self.step)
        self.get_logger().info(
            f'SwarmSyncNode ready ({self.pattern}) for {self.namespaces} @ {1.0 / self.dt:.1f} Hz')

    def _on_odom(self, ns: str, msg: Odometry) -> None:
        p, v = msg.pose.pose.position, msg.twist.twist.linear
        d = self.drones[ns]
        d.pos = np.array([p.x, p.y, p.z], dtype=float)
        d.vel = np.array([v.x, v.y, v.z], dtype=float)
        d.last_odom_t = self.now()

    def _on_mode(self, ns: str, msg: String) -> None:
        self.drones[ns].mode = msg.data

    def _on_fs(self, ns: str, msg: String) -> None:
        self.drones[ns].fs_state = msg.data

    def _on_view_limit(self, ns: str, msg: Float64MultiArray) -> None:
        d = self.drones[ns]
        d.view_limit = [float(v) for v in msg.data] if len(msg.data) == 4 else None
        d.view_limit_t = self.now()

    def _on_active_drones(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(payload, dict):
            return
        ns_list = payload.get('active_namespaces')
        if isinstance(ns_list, list):
            indices = sorted({self.namespaces.index(n) for n in ns_list if n in self.namespaces})
        else:
            raw_idx = payload.get('active_indices')
            if not isinstance(raw_idx, list):
                return
            n = len(self.namespaces)
            indices = sorted({
                int(i) for i in raw_idx
                if isinstance(i, (int, float)) and 0 <= int(i) < n
            })
        seq = payload.get('respace_seq')
        seq_val = int(seq) if isinstance(seq, (int, float)) else None
        if seq_val != self.last_respace_seq or indices != self.active_indices:
            self.pending_active_indices = indices
            self.pending_respace_seq = seq_val

    def _on_stats(self, ns: str, msg: Float64MultiArray) -> None:
        if msg.data:
            rtt_ms = float(msg.data[0])
            d = self.drones[ns]
            d.last_rtt_ms = rtt_ms
            if self.latency_enabled:
                d.delay_est.update(rtt_ms)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _build_trajectories(
        self,
        active_indices: Optional[list[int]] = None,
        transition_s: Optional[float] = None,
    ):
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        active = list(self.active_indices) if active_indices is None else list(active_indices)
        trans = float(g('formation.transition_s')) if transition_s is None else float(transition_s)
        trajs = build_formation_trajectories(
            self.pattern,
            len(self.namespaces),
            active,
            [self.drones[ns].pos for ns in self.namespaces],
            center=[float(v) for v in g('formation.center')],
            spacing=float(g('formation.spacing')),
            axis=str(g('formation.axis')),
            radius=float(g('formation.radius')),
            angular_speed=float(g('formation.angular_speed')),
            amplitude=float(g('wave.amplitude')),
            frequency=float(g('wave.frequency')),
            cycles=float(g('wave.cycles')),
            ramp_cycles=float(g('wave.ramp_cycles')),
            phase_step_rad=float(g('wave.phase_step_rad')),
            transition_s=trans,
            existing=self.trajectories,
        )
        for idx in active:
            self._validate_trajectory(self.namespaces[idx], trajs[idx])
        return trajs

    def _validate_trajectory(self, ns: str, traj) -> None:
        span = traj.duration if math.isfinite(traj.duration) else 20.0
        for k in range(201):
            p, _, _ = traj(span * k / 200.0)
            if (abs(float(p[0])) > self.xl or abs(float(p[1])) > self.yl
                    or float(p[2]) < self.zmin or float(p[2]) > self.zmax):
                raise ValueError(
                    f'{ns} trajectory reaches {p.tolist()} outside safe box '
                    f'|x|<={self.xl}, |y|<={self.yl}, {self.zmin}<=z<={self.zmax}')

    def _apply_active_update(self) -> bool:
        for ns in self.namespaces:
            if self.drones[ns].fs_state == 'estop':
                self.get_logger().error(f'{ns} failsafe estop; stopping SwarmSyncNode')
                self.done = True
                return True

        candidate = list(self.active_indices)
        if self.pending_active_indices is not None:
            if self.started:
                allowed = set(candidate)
                candidate = [i for i in self.pending_active_indices if i in allowed]
            else:
                candidate = list(self.pending_active_indices)
            self.last_respace_seq = self.pending_respace_seq
            self.pending_active_indices = None

        if self.started:
            surviving = []
            for j in candidate:
                d = self.drones[self.namespaces[j]]
                if d.mode in ('LAND', 'LANDED') or d.fs_state == 'land':
                    continue
                surviving.append(j)
            candidate = surviving

        if len(candidate) < self.min_active_drones:
            self.get_logger().error(
                f'Only {len(candidate)} active drones remain (< {self.min_active_drones}); '
                'stopping SwarmSyncNode')
            self.done = True
            return True

        if candidate != self.active_indices:
            cand_set = set(candidate)
            for j, ns in enumerate(self.namespaces):
                excluded = j not in cand_set
                self.drones[ns].excluded = excluded
                self.engine.set_active(j, not excluded)
            self.active_indices = candidate
            if self.started:
                self.trajectories = self._build_trajectories(
                    active_indices=self.active_indices,
                    transition_s=self.respace_transition_s,
                )
                self.engine.align_to(0.0)
                self.get_logger().warn(
                    f'Respaced formation to {len(self.active_indices)} drones: '
                    f'{[self.namespaces[j] for j in self.active_indices]}')
        return False

    def _publish_ref(self, ns: str, cmd, stamp, now_s: float) -> None:
        d = self.drones[ns]
        lim = d.view_limit
        if lim is not None and (d.view_limit_t is None or (now_s - d.view_limit_t) > self.view_timeout_s):
            lim = None
        pos, vel, acc = clamp_fov_command(cmd.pos, cmd.vel, cmd.acc, lim)

        sp = PoseStamped()
        sp.header.stamp = stamp
        sp.header.frame_id = 'map'
        sp.pose.position.x, sp.pose.position.y, sp.pose.position.z = (
            float(pos[0]), float(pos[1]), float(pos[2]))
        sp.pose.orientation.w = 1.0
        self.sp_pubs[ns].publish(sp)

        ref = MultiDOFJointTrajectoryPoint()
        tf = Transform()
        tf.translation.x, tf.translation.y, tf.translation.z = (
            float(pos[0]), float(pos[1]), float(pos[2]))
        tf.rotation.w = 1.0
        tw_v, tw_a = Twist(), Twist()
        tw_v.linear.x, tw_v.linear.y, tw_v.linear.z = (
            float(vel[0]), float(vel[1]), float(vel[2]))
        tw_a.linear.x, tw_a.linear.y, tw_a.linear.z = (
            float(acc[0]), float(acc[1]), float(acc[2]))
        ref.transforms, ref.velocities, ref.accelerations = [tf], [tw_v], [tw_a]
        self.traj_pubs[ns].publish(ref)

        rtt_ms = d.last_rtt_ms
        self.sync_pubs[ns].publish(Float64MultiArray(data=[
            float(cmd.gamma), float(cmd.gamma_dot), float(cmd.gamma_ddot),
            float(cmd.alpha_bar), float(cmd.tau_s), float(rtt_ms),
        ]))

    def step(self) -> None:
        if self.done:
            return
        if self._apply_active_update():
            return

        active_set = set(self.active_indices)
        active_ns = [self.namespaces[j] for j in self.active_indices]
        if any(self.drones[ns].pos is None for ns in active_ns):
            return

        if not self.started:
            if not all(self.drones[ns].mode == 'HOLD' for ns in active_ns):
                return
            self.trajectories = self._build_trajectories(active_indices=self.active_indices)
            self.engine.reset(0.0)
            for j in range(len(self.namespaces)):
                self.engine.set_active(j, j in active_set)
            self.started = True
            self.t0 = self.now()
            self.get_logger().info(f'Synchronized {self.pattern} started for {active_ns}')

        held = any(self.drones[ns].fs_state == 'hold' for ns in active_ns)
        if held and not self.paused:
            self.paused = True
            self.get_logger().warn('Failsafe HOLD active: virtual clock gamma frozen')
        elif not held and self.paused:
            self.paused = False
            self.get_logger().info('Failsafe HOLD released: virtual clock resumed')

        now_s = self.now()
        positions = []
        velocities = []
        adj_step = None
        any_stale = False
        for j, ns in enumerate(self.namespaces):
            d = self.drones[ns]
            if j not in active_set:
                if adj_step is None:
                    adj_step = self.base_adj.copy()
                adj_step[:, j] = 0.0
                positions.append(None)
                velocities.append(None)
                continue
            stale = d.last_odom_t is None or (now_s - d.last_odom_t) > self.odom_stale_s
            if stale:
                any_stale = True
                if adj_step is None:
                    adj_step = self.base_adj.copy()
                adj_step[:, j] = 0.0
                positions.append(None)
                velocities.append(None)
            else:
                positions.append(d.pos)
                velocities.append(d.vel)

        pace = self.degraded_pace if any_stale else self.tcpf_cfg.gamma_dot_nom
        taus = [
            self.drones[ns].delay_est.tau_s if self.latency_enabled else 0.0
            for ns in self.namespaces
        ]
        cmds = self.engine.step(
            self.dt, self.trajectories, positions, velocities=velocities,
            tau_leads=taus, held=held, gamma_dot_nom=pace, adjacency=adj_step,
        )

        stamp = self.get_clock().now().to_msg()
        for j, (ns, cmd) in enumerate(zip(self.namespaces, cmds)):
            if j in active_set:
                self._publish_ref(ns, cmd, stamp, now_s)

        g_mean, g_spread, max_alpha, act_n = self.engine.summary()
        t_el = self.now() - self.t0 if self.t0 is not None else 0.0
        self.swarm_status_pub.publish(Float64MultiArray(data=[
            float(t_el), float(g_mean), float(g_spread),
            float(max_alpha), float(act_n), float(1.0 if held else 0.0),
        ]))

        if not held and all(self.trajectories[j].finished(cmds[j].gamma) for j in self.active_indices):
            self.get_logger().info('Swarm synchronized mission complete')
            if self.land_at_end:
                for j in self.active_indices:
                    self.land_pubs[self.namespaces[j]].publish(Empty())
            self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = SwarmSyncNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
