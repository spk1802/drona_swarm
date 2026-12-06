#!/usr/bin/env python3
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float64MultiArray, String
from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

PALETTE = [(0.12, 0.47, 0.71), (1.00, 0.50, 0.05), (0.17, 0.63, 0.17), (0.84, 0.15, 0.16),
           (0.58, 0.40, 0.74), (0.55, 0.34, 0.29), (0.89, 0.47, 0.76), (0.09, 0.75, 0.81)]
PHASES = {0: 'waiting', 1: 'wave', 2: 'done'}


def ring_points(cx, cy, z, r, n=72):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n), z)
            for k in range(n + 1)]


def line_slots(n, cx, cy, direction_deg, delta):
    a = math.radians(direction_deg)
    return [(cx + (k - (n - 1) / 2.0) * delta * math.cos(a), cy + (k - (n - 1) / 2.0) * delta * math.sin(a))
            for k in range(n)]


def circle_slots(n, cx, cy, r):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


class SwarmViz(Node):
    def __init__(self):
        super().__init__('swarm_viz')
        defaults = {
            'drones': [''],
            'formation': 'line',
            'task_label': '',
            'line_x': 0.0, 'line_y': 0.0, 'line_z': 0.9, 'line_dir': 90.0, 'delta': 0.6,
            'circle_radius': 0.0, 'wave_amplitude': 0.25,
            'camera_height': 3.0, 'camera_hfov': 1.21126, 'image_aspect': 720.0 / 1280.0,
            'marker_margin': 0.08,
            'keepout': 0.512,
            'min_sep': 0.40,
            'status_topic': '',
            'mesh': '',
            'wave_k': 0.0,
            'trail_s': 8.0, 'rate': 10.0,
        }
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.names = [str(s).strip('/') for s in g('drones') if s]
        if not self.names:
            raise RuntimeError('swarm_viz_node needs drones:=[...]')
        self.formation = str(g('formation')).lower()
        self.c = (float(g('line_x')), float(g('line_y')))
        self.z0, self.amp = float(g('line_z')), float(g('wave_amplitude'))
        self.line_dir, self.delta = float(g('line_dir')), float(g('delta'))
        n = len(self.names)
        self.radius = float(g('circle_radius')) or self.delta / (2 * math.sin(math.pi / max(n, 2)))
        self.cam = (float(g('camera_height')), math.tan(float(g('camera_hfov')) / 2.0), float(g('image_aspect')))
        self.margin, self.keepout, self.min_sep = float(g('marker_margin')), float(g('keepout')), float(g('min_sep'))
        self.mesh, self.trail_s = str(g('mesh')), float(g('trail_s'))
        self.wave_k = float(g('wave_k'))
        self.label = str(g('task_label')) or {'line': 'TASK1', 'circle': 'TASK2'}.get(self.formation, 'swarm')

        self.gt = {ns: None for ns in self.names}
        self.est = {ns: None for ns in self.names}
        self.ref = {ns: None for ns in self.names}
        self.mode = {ns: '?' for ns in self.names}
        self.trail = {ns: deque() for ns in self.names}
        self.ref_trail = {ns: deque() for ns in self.names}
        self.status = None
        for ns in self.names:
            self.create_subscription(Odometry, f'/{ns}/ground_truth/odom', lambda m, k=ns: self._gt(k, m), 10)
            self.create_subscription(Odometry, f'/{ns}/state_estimate', lambda m, k=ns: self._est(k, m), 10)
            self.create_subscription(MultiDOFJointTrajectoryPoint, f'/{ns}/trajectory_ref',
                                     lambda m, k=ns: self._ref(k, m), 10)
            self.create_subscription(String, f'/{ns}/flight_mode',
                                     lambda m, k=ns: self.mode.__setitem__(k, m.data), 10)
        if str(g('status_topic')):
            self.create_subscription(Float64MultiArray, str(g('status_topic')),
                                     lambda m: setattr(self, 'status', list(m.data)), 10)
        self.pub = self.create_publisher(MarkerArray, '/swarm_viz/markers', 5)
        self._cleared = False
        self.create_timer(1.0 / float(g('rate')), self._tick)
        self.get_logger().info(f'RViz markers for {self.names} ({self.formation}) on /swarm_viz/markers')

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _gt(self, k, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        self.gt[k] = ((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))

    def _est(self, k, m):
        p = m.pose.pose.position
        self.est[k] = (p.x, p.y, p.z)

    def _ref(self, k, m):
        if not m.transforms:
            return
        t = m.transforms[0].translation
        v = m.velocities[0].linear if m.velocities else None
        self.ref[k] = ((t.x, t.y, t.z), (v.x, v.y, v.z) if v else (0.0, 0.0, 0.0))

    @staticmethod
    def _col(rgb, a=1.0):
        return ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=float(a))

    def _m(self, ns, mid, typ, rgb=(1, 1, 1), a=1.0, scale=(0.02, 0.02, 0.02), pts=None, pos=None):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
        m.pose.orientation.w = 1.0
        if pos is not None:
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(c) for c in pos)
        m.scale.x, m.scale.y, m.scale.z = (float(s) for s in scale)
        m.color = self._col(rgb, a)
        if pts is not None:
            m.points = [Point(x=float(p[0]), y=float(p[1]), z=float(p[2])) for p in pts]
        return m

    def _text(self, ns, mid, txt, pos, h=0.06, rgb=(1, 1, 1)):
        m = self._m(ns, mid, Marker.TEXT_VIEW_FACING, rgb, 1.0, (0, 0, h), pos=pos)
        m.text = txt.replace(' ', '_')
        return m

    def _static(self):
        out = []
        cx, cy = self.c
        n = len(self.names)
        z_top = self.z0 + self.amp
        if self.formation == 'circle':
            out.append(self._m('formation', 0, Marker.LINE_STRIP, (0.9, 0.9, 0.9), 0.9, (0.012, 0, 0),
                               ring_points(cx, cy, self.z0, self.radius)))
            for k, z in enumerate((self.z0 - self.amp, z_top)):
                out.append(self._m('formation', 1 + k, Marker.LINE_STRIP, (0.6, 0.8, 1.0), 0.35, (0.006, 0, 0),
                                   ring_points(cx, cy, z, self.radius)))
            out.append(self._m('formation', 3, Marker.LINE_STRIP, (0.6, 0.6, 0.6), 0.5, (0.006, 0, 0),
                               ring_points(cx, cy, 0.002, self.radius)))
            slots = circle_slots(n, cx, cy, self.radius)
        elif self.formation == 'line':
            slots = line_slots(n, cx, cy, self.line_dir, self.delta)
            a = math.radians(self.line_dir)
            half = (n - 1) / 2.0 * self.delta + 0.3
            ends = [(cx - half * math.cos(a), cy - half * math.sin(a)),
                    (cx + half * math.cos(a), cy + half * math.sin(a))]
            for k, (z, al, w) in enumerate(((self.z0, 0.9, 0.012), (self.z0 - self.amp, 0.35, 0.006),
                                            (z_top, 0.35, 0.006), (0.002, 0.5, 0.006))):
                out.append(self._m('formation', k, Marker.LINE_STRIP, (0.9, 0.9, 0.9) if k == 0 else (0.6, 0.8, 1.0),
                                   al, (w, 0, 0), [(e[0], e[1], z) for e in ends]))
        else:
            slots = []
        for k, (x, y) in enumerate(slots):
            out.append(self._m('formation', 10 + k, Marker.CYLINDER, (0.9, 0.9, 0.9), 0.35, (0.06, 0.06, 0.004),
                               pos=(x, y, self.z0)))
            out.append(self._m('formation', 30 + k, Marker.LINE_LIST, (0.6, 0.6, 0.6), 0.4, (0.004, 0, 0),
                               [(x, y, 0.0), (x, y, self.z0)]))
        out.append(self._m('formation', 50, Marker.LINE_LIST, (1, 1, 1), 0.7, (0.008, 0, 0),
                           [(cx - 0.05, cy, self.z0), (cx + 0.05, cy, self.z0),
                            (cx, cy - 0.05, self.z0), (cx, cy + 0.05, self.z0)]))
        h, tan_h, asp = self.cam

        def rect(z, m=0.0):
            hx, hy = (h - z) * tan_h * asp - m, (h - z) * tan_h - m
            c4 = [(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy), (hx, hy)]
            return [(x, y, z) for x, y in c4], hx, hy
        floor, _, _ = rect(0.0)
        frus = []
        for p in floor[:4]:
            frus += [(0.0, 0.0, h), p]
        out.append(self._m('camera', 0, Marker.LINE_LIST, (0.4, 0.6, 1.0), 0.25, (0.004, 0, 0), frus))
        out.append(self._m('camera', 1, Marker.LINE_STRIP, (0.4, 0.6, 1.0), 0.35, (0.006, 0, 0), floor))
        top, _, _ = rect(z_top)
        out.append(self._m('camera', 2, Marker.LINE_STRIP, (0.4, 0.6, 1.0), 0.9, (0.01, 0, 0), top))
        use, _, _ = rect(z_top, self.margin)
        out.append(self._m('camera', 3, Marker.LINE_STRIP, (0.3, 0.9, 0.4), 0.9, (0.008, 0, 0), use))
        out.append(self._m('camera', 4, Marker.CUBE, (0.2, 0.2, 0.25), 0.9, (0.06, 0.1, 0.04), pos=(0, 0, h)))
        return out

    def _tick(self):
        now = self._now()
        arr = MarkerArray()
        if not self._cleared:
            d = Marker()
            d.action = Marker.DELETEALL
            arr.markers.append(d)
            self._cleared = True
        arr.markers += self._static()
        pos = {ns: self.gt[ns][0] if self.gt[ns] else self.est[ns] for ns in self.names}
        near = {ns: False for ns in self.names}
        best = (math.inf, None, None)
        for a in range(len(self.names)):
            for b in range(a + 1, len(self.names)):
                pa, pb = pos[self.names[a]], pos[self.names[b]]
                if pa is None or pb is None or (pa[2] < 0.1 and pb[2] < 0.1):
                    continue
                dd = math.dist(pa, pb)
                if dd < self.keepout:
                    near[self.names[a]] = near[self.names[b]] = True
                if dd < best[0]:
                    best = (dd, self.names[a], self.names[b])

        for i, ns in enumerate(self.names):
            rgb = PALETTE[i % len(PALETTE)]
            gt, est, ref = self.gt[ns], self.est[ns], self.ref[ns]
            p = pos[ns]
            if gt is not None:
                tr = self.trail[ns]
                tr.append((now, gt[0]))
                if self.mesh:
                    m = self._m('drones', i, Marker.MESH_RESOURCE, rgb, 1.0, (1, 1, 1), pos=gt[0])
                    m.mesh_resource = self.mesh
                else:
                    m = self._m('drones', i, Marker.CUBE, rgb, 1.0, (0.164, 0.164, 0.05), pos=gt[0])
                m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = gt[1]
                arr.markers.append(m)
            if est is not None:
                arr.markers.append(self._m('estimate', i, Marker.SPHERE, (1, 1, 1), 0.8, (0.03, 0.03, 0.03),
                                           pos=est))
            if ref is not None:
                rp, rv = ref
                self.ref_trail[ns].append((now, rp))
                arr.markers.append(self._m('reference', i, Marker.SPHERE, rgb, 0.35, (0.07, 0.07, 0.07), pos=rp))
                arr.markers.append(self._m('reference', 100 + i, Marker.ARROW, rgb, 0.9, (0.012, 0.025, 0.03),
                                           [rp, tuple(rp[k] + rv[k] for k in range(3))]))
                if p is not None:
                    arr.markers.append(self._m('reference', 200 + i, Marker.LINE_LIST, (1, 0.2, 0.2), 0.9,
                                               (0.006, 0, 0), [p, rp]))
            for dq in (self.trail[ns], self.ref_trail[ns]):
                while dq and dq[0][0] < now - self.trail_s:
                    dq.popleft()
            if len(self.trail[ns]) > 1:
                arr.markers.append(self._m('trails', i, Marker.LINE_STRIP, rgb, 0.9, (0.01, 0, 0),
                                           [q for _, q in self.trail[ns]]))
            if len(self.ref_trail[ns]) > 1:
                arr.markers.append(self._m('trails', 100 + i, Marker.LINE_STRIP, rgb, 0.4, (0.004, 0, 0),
                                           [q for _, q in self.ref_trail[ns]]))
            if p is not None:
                arr.markers.append(self._m('keepout', i, Marker.SPHERE, (1, 0.1, 0.1) if near[ns] else rgb,
                                           0.25 if near[ns] else 0.08, (self.keepout,) * 3, pos=p))
                tag = ns.rsplit('_', 1)[-1] + ('' if self.mode[ns] == 'HOLD' else f'|{self.mode[ns]}')
                arr.markers.append(self._text('labels', i, tag, (p[0], p[1], p[2] + 0.12), 0.06, rgb))

        if best[1] is not None:
            dd, a, b = best
            rgb = (0.2, 0.9, 0.3) if dd >= self.keepout else (1.0, 0.6, 0.1) if dd >= self.min_sep else (1, 0.1, 0.1)
            arr.markers.append(self._m('closest', 0, Marker.LINE_LIST, rgb, 0.9, (0.01, 0, 0), [pos[a], pos[b]]))
        wave = self._wave_curve()
        if wave:
            arr.markers.append(self._m('wave', 0, Marker.LINE_STRIP, (1.0, 0.85, 0.1), 0.95, (0.014, 0, 0), wave))
        else:
            d = Marker()
            d.header.frame_id, d.ns, d.id, d.action = 'map', 'wave', 0, Marker.DELETE
            arr.markers.append(d)
        top = self.label
        if self.status:
            s = self.status
            top += f'|{PHASES.get(int(s[0]), "?")}|sigma={s[2]:.2f}' + ('|PAUSED' if s[6] > 0.5 else '')
        lines = [top]
        if best[1] is not None:
            lines.append(f'closest={best[0] * 100:.0f}cm')
        h, tan_h, asp = self.cam
        arr.markers.append(self._text('hud', 0, '\n'.join(lines), (-h * tan_h * asp - 0.3, 0.0, 1.9), 0.08))
        self.pub.publish(arr)

    def _wave_curve(self):
        refs = [self.ref[ns][0] for ns in self.names if self.ref[ns] is not None]
        if not self.wave_k or len(refs) < 2 or self.formation not in ('line', 'circle'):
            return []
        cx, cy = self.c
        if self.formation == 'line':
            a = math.radians(self.line_dir)
            ux, uy = math.cos(a), math.sin(a)
            u = [(x - cx) * ux + (y - cy) * uy for x, y, _ in refs]
        else:
            u = [math.atan2(y - cy, x - cx) for x, y, _ in refs]
        z = np.array([p[2] for p in refs])
        ku = self.wave_k * np.array(u)
        if len(refs) >= 4:
            M = np.stack([np.ones_like(ku), np.cos(ku), np.sin(ku)], axis=1)
            (c0, C, S), *_ = np.linalg.lstsq(M, z, rcond=None)
        else:
            c0 = self.z0
            M = np.stack([np.cos(ku), np.sin(ku)], axis=1)
            (C, S), *_ = np.linalg.lstsq(M, z - c0, rcond=None)
        if math.hypot(C, S) < 0.01:
            return []
        zf = lambda uu: c0 + C * math.cos(self.wave_k * uu) + S * math.sin(self.wave_k * uu)  # noqa: E731
        if self.formation == 'line':
            half = (len(self.names) - 1) / 2.0 * self.delta + 0.3
            return [(cx + uu * ux, cy + uu * uy, zf(uu))
                    for uu in np.linspace(-half, half, 121)]
        return [(cx + self.radius * math.cos(t), cy + self.radius * math.sin(t), zf(t))
                for t in np.linspace(-math.pi, math.pi, 181)]


def main(args=None):
    rclpy.init(args=args)
    node = SwarmViz()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
