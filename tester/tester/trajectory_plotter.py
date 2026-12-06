#!/usr/bin/env python3

import math
import os
import re
import threading
from collections import deque
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from nav_msgs.msg import Odometry
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.lines import Line2D

HAS_3D = False
try:
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
    import matplotlib.projections as proj
    if '3d' in proj.get_projection_names():
        HAS_3D = True
except Exception:
    HAS_3D = False


MAX_DRONES = 10


def create_ring_buffer(maxlen: int):
    return {
        't': deque(maxlen=maxlen),
        'x': deque(maxlen=maxlen),
        'y': deque(maxlen=maxlen),
        'z': deque(maxlen=maxlen),
        'vx': deque(maxlen=maxlen),
        'vy': deque(maxlen=maxlen),
        'vz': deque(maxlen=maxlen),
    }


def natural_key(text: str):
    return [int(c) if c.isdigit() else c for c in re.split(r'(\d+)', text)]


def compute_grid_dims(n: int):
    if n <= 3:
        return 1, n
    return 2, math.ceil(n / 2)


class DynamicSwarmPlotter(Node):
    def __init__(self):
        super().__init__('dynamic_swarm_plotter')

        self.declare_parameter('drone_prefix', 'pluto_')
        self.declare_parameter('max_points', 5000)
        self.declare_parameter('plot_stride', 2)
        self.declare_parameter('save_on_exit', True)
        self.declare_parameter('output_dir', './plots')
        self.declare_parameter('file_format', 'png')
        self.declare_parameter('dpi', 300)

        self.drone_prefix = self.get_parameter('drone_prefix').value
        self.max_points = self.get_parameter('max_points').value
        self.plot_stride = max(1, self.get_parameter('plot_stride').value)
        self.save_on_exit = self.get_parameter('save_on_exit').value
        self.output_dir = self.get_parameter('output_dir').value
        self.file_format = self.get_parameter('file_format').value
        self.dpi = self.get_parameter('dpi').value

        self.lock = threading.Lock()
        self.start_time = None
        self.cb_group = ReentrantCallbackGroup()

        self.drones = {}
        self.drone_list = []
        self.active_idx = 0
        self.subs_list = []

        if not HAS_3D:
            self.get_logger().warn(
                "Matplotlib 3D projection unavailable (pip/apt conflict). "
                "Using 2D Top-Down (X-Y) view."
            )

        self.discover_drones()
        self.create_timer(1.0, self.discover_drones, callback_group=self.cb_group)

        self.get_logger().info(
            f"Dynamic Swarm Plotter started (0 pre-made topics; discovers up to {MAX_DRONES} active drones).\n"
            "  Controls in Plot Window:\n"
            "  - '1'-'9', '0' : Select discovered drone 1-10 directly\n"
            "  - 'n' / 'b'    : Cycle Next / Previous discovered drone\n"
            "  - 'p'          : Save current window snapshot\n"
            "  - 'a'          : Save individual graphs + adaptive grid + swarm plot"
        )

    def get_elapsed_time(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
        return now - self.start_time

    def discover_drones(self):
        if len(self.drones) >= MAX_DRONES:
            return

        topic_names_and_types = self.get_topic_names_and_types()
        pattern = re.compile(
            rf'^/({re.escape(self.drone_prefix)}[^/]+)/(ground_truth/odom|state_estimate|trajectory_ref)$'
        )

        for topic_name, _ in topic_names_and_types:
            match = pattern.match(topic_name)
            if match:
                drone_name = match.group(1)
                if drone_name not in self.drones and len(self.drones) < MAX_DRONES:
                    if self.count_publishers(topic_name) > 0:
                        self.register_drone(drone_name)

    def register_drone(self, drone_name: str):
        drone_name = drone_name.strip('/')
        with self.lock:
            if drone_name in self.drones or len(self.drones) >= MAX_DRONES:
                return
            self.drones[drone_name] = {
                'gt': create_ring_buffer(self.max_points),
                'est': create_ring_buffer(self.max_points),
                'ref': create_ring_buffer(self.max_points),
            }
            self.drone_list.append(drone_name)
            self.drone_list.sort(key=natural_key)
            count = len(self.drone_list)

        self.subs_list.append(
            self.create_subscription(
                Odometry,
                f'/{drone_name}/ground_truth/odom',
                lambda msg, d=drone_name: self.odom_cb(msg, d, 'gt'),
                10,
                callback_group=self.cb_group,
            )
        )
        self.subs_list.append(
            self.create_subscription(
                Odometry,
                f'/{drone_name}/state_estimate',
                lambda msg, d=drone_name: self.odom_cb(msg, d, 'est'),
                10,
                callback_group=self.cb_group,
            )
        )
        self.subs_list.append(
            self.create_subscription(
                MultiDOFJointTrajectoryPoint,
                f'/{drone_name}/trajectory_ref',
                lambda msg, d=drone_name: self.ref_cb(msg, d),
                10,
                callback_group=self.cb_group,
            )
        )
        self.get_logger().info(f'Discovered active drone: /{drone_name} (Total active: {count})')

    def odom_cb(self, msg: Odometry, drone_name: str, stream: str):
        with self.lock:
            t = self.get_elapsed_time()
            buf = self.drones[drone_name][stream]
            buf['t'].append(t)
            buf['x'].append(msg.pose.pose.position.x)
            buf['y'].append(msg.pose.pose.position.y)
            buf['z'].append(msg.pose.pose.position.z)
            buf['vx'].append(msg.twist.twist.linear.x)
            buf['vy'].append(msg.twist.twist.linear.y)
            buf['vz'].append(msg.twist.twist.linear.z)

    def ref_cb(self, msg: MultiDOFJointTrajectoryPoint, drone_name: str):
        if not msg.transforms:
            return
        with self.lock:
            t = self.get_elapsed_time()
            buf = self.drones[drone_name]['ref']
            buf['t'].append(t)
            buf['x'].append(msg.transforms[0].translation.x)
            buf['y'].append(msg.transforms[0].translation.y)
            buf['z'].append(msg.transforms[0].translation.z)

            if msg.velocities:
                buf['vx'].append(msg.velocities[0].linear.x)
                buf['vy'].append(msg.velocities[0].linear.y)
                buf['vz'].append(msg.velocities[0].linear.z)
            else:
                buf['vx'].append(0.0)
                buf['vy'].append(0.0)
                buf['vz'].append(0.0)

    def save_current_figure(self, fig, prefix='snapshot'):
        os.makedirs(self.output_dir, exist_ok=True)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        filename = os.path.join(self.output_dir, f'{prefix}_{timestamp}.{self.file_format}')
        fig.savefig(filename, dpi=self.dpi, bbox_inches='tight')
        self.get_logger().info(f'Saved snapshot: {os.path.abspath(filename)}')

    def _plot_spatial(self, ax, x, y, z, style, **kwargs):
        if HAS_3D:
            ax.plot(x, y, z, style, **kwargs)
        else:
            ax.plot(x, y, style, **kwargs)

    def _setup_spatial_ax(self, fig, *args, title=''):
        if HAS_3D:
            ax = fig.add_subplot(*args, projection='3d')
            ax.set_zlabel('Z (m)')
        else:
            ax = fig.add_subplot(*args)
            ax.set_aspect('equal', adjustable='datalim')
            ax.grid(True)
        ax.set_title(title)
        ax.set_xlabel('X (m)')
        ax.set_ylabel('Y (m)')
        return ax

    def save_all_drones_figures(self):
        os.makedirs(self.output_dir, exist_ok=True)
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

        with self.lock:
            snapshot = {
                d: {
                    stream: {k: list(v) for k, v in self.drones[d][stream].items()}
                    for stream in ['gt', 'est', 'ref']
                }
                for d in self.drone_list
            }

        active_drones = [
            d for d, data in snapshot.items()
            if data['gt']['t'] or data['est']['t'] or data['ref']['t']
        ]
        num_active = len(active_drones)
        if num_active == 0:
            self.get_logger().warn('No drone data recorded; nothing to save.')
            return

        cmap = plt.get_cmap('tab10')
        mode_lbl = '3D' if HAS_3D else '2D X-Y'

        for drone_name in active_drones:
            gt, est, ref = snapshot[drone_name]['gt'], snapshot[drone_name]['est'], snapshot[drone_name]['ref']
            fig = plt.figure(figsize=(14, 8))
            fig.suptitle(f'Drone: {drone_name} Trajectory Comparison', fontsize=14)

            ax_x = fig.add_subplot(3, 3, 1)
            ax_y = fig.add_subplot(3, 3, 4)
            ax_z = fig.add_subplot(3, 3, 7)
            ax_vx = fig.add_subplot(3, 3, 2)
            ax_vy = fig.add_subplot(3, 3, 5)
            ax_vz = fig.add_subplot(3, 3, 8)
            ax_sp = self._setup_spatial_ax(fig, 1, 3, 3, title=f'{mode_lbl} Path ({drone_name})')

            for ax, key, lbl in zip([ax_x, ax_y, ax_z], ['x', 'y', 'z'], ['X (m)', 'Y (m)', 'Z (m)']):
                if gt['t']: ax.plot(gt['t'], gt[key], 'g-', label='Ground Truth')
                if est['t']: ax.plot(est['t'], est[key], 'b--', label='Estimate')
                if ref['t']: ax.plot(ref['t'], ref[key], 'r:', label='Reference')
                ax.set_ylabel(lbl)
                ax.grid(True)
            ax_x.set_title('Position vs Time')
            ax_x.legend(loc='upper right', fontsize='small')
            ax_z.set_xlabel('Time (s)')

            for ax, key, lbl in zip([ax_vx, ax_vy, ax_vz], ['vx', 'vy', 'vz'], ['Vx (m/s)', 'Vy (m/s)', 'Vz (m/s)']):
                if gt['t']: ax.plot(gt['t'], gt[key], 'g-', label='Ground Truth')
                if est['t']: ax.plot(est['t'], est[key], 'b--', label='Estimate')
                if ref['t']: ax.plot(ref['t'], ref[key], 'r:', label='Reference')
                ax.set_ylabel(lbl)
                ax.grid(True)
            ax_vx.set_title('Velocity vs Time')
            ax_vz.set_xlabel('Time (s)')

            if gt['x']: self._plot_spatial(ax_sp, gt['x'], gt['y'], gt['z'], 'g-', label='Ground Truth')
            if est['x']: self._plot_spatial(ax_sp, est['x'], est['y'], est['z'], 'b--', label='Estimate')
            if ref['x']: self._plot_spatial(ax_sp, ref['x'], ref['y'], ref['z'], 'r:', label='Reference')
            ax_sp.legend(loc='upper right', fontsize='small')

            fig.tight_layout()
            fname = os.path.join(self.output_dir, f'{drone_name}_{timestamp}.{self.file_format}')
            fig.savefig(fname, dpi=self.dpi, bbox_inches='tight')
            plt.close(fig)
            self.get_logger().info(f'Saved individual plot: {os.path.abspath(fname)}')

        if num_active > 1:
            rows, cols = compute_grid_dims(num_active)
            fig_grid = plt.figure(figsize=(4 * cols, 4 * rows))
            fig_grid.suptitle(f'Swarm {mode_lbl} Overview ({num_active} Drones)', fontsize=14)

            for i, drone_name in enumerate(active_drones):
                ax = self._setup_spatial_ax(fig_grid, rows, cols, i + 1, title=drone_name)
                gt, est, ref = snapshot[drone_name]['gt'], snapshot[drone_name]['est'], snapshot[drone_name]['ref']
                if gt['x']: self._plot_spatial(ax, gt['x'], gt['y'], gt['z'], 'g-', label='GT')
                if est['x']: self._plot_spatial(ax, est['x'], est['y'], est['z'], 'b--', label='Est')
                if ref['x']: self._plot_spatial(ax, ref['x'], ref['y'], ref['z'], 'r:', label='Ref')
                if i == 0:
                    ax.legend(loc='upper right', fontsize='x-small')

            fig_grid.tight_layout()
            fname_grid = os.path.join(
                self.output_dir, f'swarm_grid_{num_active}drones_{timestamp}.{self.file_format}'
            )
            fig_grid.savefig(fname_grid, dpi=self.dpi, bbox_inches='tight')
            plt.close(fig_grid)
            self.get_logger().info(f'Saved {rows}x{cols} swarm grid: {os.path.abspath(fname_grid)}')

            fig_swarm = plt.figure(figsize=(11, 9))
            ax_swarm = self._setup_spatial_ax(
                fig_swarm, 1, 1, 1, title=f'Combined {mode_lbl} Trajectory ({num_active} Drones)'
            )
            drone_handles = []
            for i, drone_name in enumerate(active_drones):
                c = cmap(i % 10)
                gt, est, ref = snapshot[drone_name]['gt'], snapshot[drone_name]['est'], snapshot[drone_name]['ref']
                if gt['x']: self._plot_spatial(ax_swarm, gt['x'], gt['y'], gt['z'], '-', color=c, linewidth=1.8)
                if est['x']: self._plot_spatial(ax_swarm, est['x'], est['y'], est['z'], '--', color=c, linewidth=1.5)
                if ref['x']: self._plot_spatial(ax_swarm, ref['x'], ref['y'], ref['z'], ':', color=c, linewidth=1.5)
                drone_handles.append(Line2D([0], [0], color=c, lw=2, label=drone_name))

            style_handles = [
                Line2D([0], [0], color='k', lw=1.8, linestyle='-', label='Ground Truth'),
                Line2D([0], [0], color='k', lw=1.5, linestyle='--', label='Estimate'),
                Line2D([0], [0], color='k', lw=1.5, linestyle=':', label='Reference'),
            ]
            ax_swarm.legend(handles=drone_handles + style_handles, loc='upper right', fontsize='small', ncol=2)
            fname_swarm = os.path.join(
                self.output_dir, f'swarm_combined_{num_active}drones_{timestamp}.{self.file_format}'
            )
            fig_swarm.savefig(fname_swarm, dpi=self.dpi, bbox_inches='tight')
            plt.close(fig_swarm)
            self.get_logger().info(f'Saved combined swarm plot: {os.path.abspath(fname_swarm)}')


def main(args=None):
    rclpy.init(args=args)
    node = DynamicSwarmPlotter()

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    fig = plt.figure(figsize=(16, 9))
    fig.canvas.manager.set_window_title(
        "Dynamic Swarm Plotter (Keys: 1-9, 0 select | 'n'/'b' cycle | 'p' save view | 'a' save all)"
    )

    ax_x = fig.add_subplot(3, 3, 1)
    ax_y = fig.add_subplot(3, 3, 4)
    ax_z = fig.add_subplot(3, 3, 7)

    ax_vx = fig.add_subplot(3, 3, 2)
    ax_vy = fig.add_subplot(3, 3, 5)
    ax_vz = fig.add_subplot(3, 3, 8)

    ax_sp = node._setup_spatial_ax(fig, 1, 3, 3, title='Swarm Trajectory (Waiting for active drones...)')
    cmap = plt.get_cmap('tab10')

    axes_2d = {'x': ax_x, 'y': ax_y, 'z': ax_z, 'vx': ax_vx, 'vy': ax_vy, 'vz': ax_vz}
    labels_2d = {'x': 'X (m)', 'y': 'Y (m)', 'z': 'Z (m)', 'vx': 'Vx (m/s)', 'vy': 'Vy (m/s)', 'vz': 'Vz (m/s)'}
    lines_2d = {}
    for key, ax in axes_2d.items():
        lines_2d[key] = {
            'gt': ax.plot([], [], 'g-', lw=1.5, label='Ground Truth')[0],
            'est': ax.plot([], [], 'b--', lw=1.5, label='Estimate')[0],
            'ref': ax.plot([], [], 'r:', lw=1.5, label='Reference')[0],
        }
        ax.set_ylabel(labels_2d[key])
        ax.grid(True)

    ax_x.set_title('Waiting for active drones...')
    ax_x.legend(loc='upper right', fontsize='small')
    ax_z.set_xlabel('Time (s)')
    ax_vz.set_xlabel('Time (s)')

    lines_sp = {}

    def on_key(event):
        if not node.drone_list:
            return
        if event.key == 'n':
            node.active_idx = (node.active_idx + 1) % len(node.drone_list)
        elif event.key == 'b':
            node.active_idx = (node.active_idx - 1) % len(node.drone_list)
        elif event.key in [str(i) for i in range(1, 10)] + ['0']:
            idx = 9 if event.key == '0' else int(event.key) - 1
            if idx < len(node.drone_list):
                node.active_idx = idx
        elif event.key == 'p':
            active_name = node.drone_list[node.active_idx]
            node.save_current_figure(fig, prefix=f'snapshot_{active_name}')
        elif event.key == 'a':
            node.save_all_drones_figures()

    fig.canvas.mpl_connect('key_press_event', on_key)

    def update_plot(frame):
        s = node.plot_stride
        with node.lock:
            if not node.drone_list:
                return
            num_drones = len(node.drone_list)
            node.active_idx %= num_drones
            active_drone = node.drone_list[node.active_idx]
            drone_names = list(node.drone_list)

            active_data = {
                stream: {k: list(v)[::s] for k, v in node.drones[active_drone][stream].items()}
                for stream in ['gt', 'est', 'ref']
            }
            all_sp = {
                d: {
                    stream: (
                        list(node.drones[d][stream]['x'])[::s],
                        list(node.drones[d][stream]['y'])[::s],
                        list(node.drones[d][stream]['z'])[::s],
                    )
                    for stream in ['gt', 'est', 'ref']
                }
                for d in drone_names
            }

        for key, ax in axes_2d.items():
            for stream in ['gt', 'est', 'ref']:
                t_vals = active_data[stream]['t']
                y_vals = active_data[stream][key]
                n = min(len(t_vals), len(y_vals))
                lines_2d[key][stream].set_data(t_vals[:n], y_vals[:n])
            ax.relim()
            ax.autoscale_view()

        key_hint = '0' if node.active_idx == 9 else str(node.active_idx + 1)
        ax_x.set_title(
            f'[{active_drone}] Position vs Time (Key [{key_hint}] | Drone {node.active_idx + 1} of {num_drones})'
        )
        ax_vx.set_title(f'[{active_drone}] Velocity vs Time')

        xs, ys, zs = [], [], []
        legend_handles = []
        for i, d_name in enumerate(drone_names):
            c = cmap(i % 10)
            if d_name not in lines_sp:
                if HAS_3D:
                    lines_sp[d_name] = {
                        'gt': ax_sp.plot([], [], [], '-', color=c)[0],
                        'est': ax_sp.plot([], [], [], '--', color=c)[0],
                        'ref': ax_sp.plot([], [], [], ':', color=c)[0],
                    }
                else:
                    lines_sp[d_name] = {
                        'gt': ax_sp.plot([], [], '-', color=c)[0],
                        'est': ax_sp.plot([], [], '--', color=c)[0],
                        'ref': ax_sp.plot([], [], ':', color=c)[0],
                    }

            is_active = (i == node.active_idx)
            lw = 2.4 if is_active else 1.1
            alpha = 1.0 if is_active else 0.4

            for stream in ['gt', 'est', 'ref']:
                x, y, z = all_sp[d_name][stream]
                n = min(len(x), len(y), len(z))
                line = lines_sp[d_name][stream]
                line.set_color(c)
                if n > 0:
                    if HAS_3D:
                        line.set_data_3d(x[:n], y[:n], z[:n])
                    else:
                        line.set_data(x[:n], y[:n])
                    line.set_linewidth(lw)
                    line.set_alpha(alpha)
                    xs.extend(x[:n])
                    ys.extend(y[:n])
                    zs.extend(z[:n])

            legend_handles.append(
                Line2D([0], [0], color=c, lw=2.5 if is_active else 1.2, label=d_name)
            )

        if xs and ys:
            margin = 0.5
            ax_sp.set_xlim(min(xs) - margin, max(xs) + margin)
            ax_sp.set_ylim(min(ys) - margin, max(ys) + margin)
            if HAS_3D and zs:
                ax_sp.set_zlim(min(zs) - margin, max(zs) + margin)

        mode_str = '3D' if HAS_3D else '2D X-Y'
        ax_sp.set_title(f'Swarm {mode_str} ({num_drones} Active | Solid=GT, Dash=Est, Dot=Ref)')
        if legend_handles:
            ax_sp.legend(
                handles=legend_handles,
                loc='upper right',
                fontsize='x-small',
                ncol=2 if num_drones > 5 else 1,
            )

    ani = animation.FuncAnimation(fig, update_plot, interval=250, cache_frame_data=False)
    plt.tight_layout()

    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        if node.save_on_exit:
            node.save_all_drones_figures()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
