from dataclasses import dataclass, replace
from math import atan2, cos, hypot, pi, sin, sqrt, tan
from typing import Dict, List, Tuple

from magis_ros_controller.sync.tcpf import TCPFConfig, TrajectorySyncEngine


@dataclass
class WaveParams:
    z0: float = 0.9
    amp: float = 0.25
    period: float = 6.2
    phase_step_deg: float = 90.0
    cycles: float = 3.0
    ramp_time: float = 2.0
    k_sigma: float = 2.0
    min_sep: float = 0.40
    align_tol: float = 0.10
    z_tol: float = 0.04
    settle_time: float = 2.0
    shape: str = 'line'
    circle_period: float = 30.0
    k_wave: int = 1
    ccw: bool = True
    centre: Tuple[float, float] = (0.0, 0.0)
    clock: str = 'leader'
    sync_a: float = 2.0
    sync_b: float = 2.5
    sync_d: float = 1.2
    sync_rate_min: float = 0.2

    @property
    def duration(self):
        return self.cycles * self.period


@dataclass
class Ref:
    x: float
    y: float
    z: float
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    ax: float = 0.0
    ay: float = 0.0
    az: float = 0.0

    @property
    def pos(self):
        return (self.x, self.y, self.z)

    @property
    def vel(self):
        return (self.vx, self.vy, self.vz)

    @property
    def acc(self):
        return (self.ax, self.ay, self.az)


def line_slots(n, centre_xy, direction_deg, delta):
    a = direction_deg * pi / 180.0
    ux, uy = cos(a), sin(a)
    return [(centre_xy[0] + (k - (n - 1) / 2.0) * delta * ux,
             centre_xy[1] + (k - (n - 1) / 2.0) * delta * uy) for k in range(n)]


def circle_slots(n, centre_xy, radius, start_angle=0.0):
    return [(centre_xy[0] + radius * cos(start_angle + 2.0 * pi * k / n),
             centre_xy[1] + radius * sin(start_angle + 2.0 * pi * k / n)) for k in range(n)]


def circle_radius(n, delta):
    return delta / (2.0 * sin(pi / max(n, 2)))


def camera_view(z_top, camera_height=3.0, hfov=1.21126, aspect=720.0 / 1280.0):
    tan_h = tan(hfov / 2.0)
    dist = camera_height - z_top
    return dist * tan_h * aspect, dist * tan_h


def assign_slots(positions: Dict[str, Tuple[float, float]], slots: List[Tuple[float, float]]):
    from itertools import permutations
    names = sorted(positions)
    if len(names) != len(slots):
        raise ValueError(f'{len(names)} drones for {len(slots)} slots')
    best, best_cost = None, float('inf')
    for perm in permutations(range(len(slots))):
        c = sum((positions[nm][0] - slots[k][0]) ** 2 + (positions[nm][1] - slots[k][1]) ** 2
                for nm, k in zip(names, perm))
        if c < best_cost:
            best, best_cost = perm, c
    return dict(zip(names, best))


class WaveLeader:
    def __init__(self, p: WaveParams, slots: Dict[str, Tuple[float, float]],
                 index: Dict[str, int] = None):
        self.p = p
        self.slots = dict(slots)
        self.ids = sorted(self.slots)
        self.index = dict(index) if index else {d: k for k, d in enumerate(self.ids)}
        self.phase = 'HOLD'
        self.t_task = 0.0
        self.t_L = 0.0
        self.sigma = 0.0
        self.ramp = 0.0
        self.ramp_rate = 0.0
        self._settled = 0.0
        self._decel = False
        self._t_dec = 0.0
        self.paused_sep = False
        self.e_max = 0.0
        self.hold_err = (float('inf'), float('inf'))
        self.min_dist = float('inf')
        cx, cy = p.centre
        self.polar = {d: (hypot(x - cx, y - cy), atan2(y - cy, x - cx))
                      for d, (x, y) in self.slots.items()}
        if p.clock not in ('leader', 'tcpf'):
            raise ValueError(f"clock must be 'leader' or 'tcpf', got '{p.clock}'")
        self.sync = None
        self.tl = {d: 0.0 for d in self.ids}
        self.rate = {d: 0.0 for d in self.ids}
        self.spread = 0.0
        self.alpha = {d: 0.0 for d in self.ids}
        if p.clock == 'tcpf':
            self.sync = TrajectorySyncEngine(len(self.ids), TCPFConfig(
                a=p.sync_a, b=p.sync_b, d=p.sync_d, gamma_dot_min=p.sync_rate_min, max_z_speed=0.0,
                gamma_dot_max=1.0))

    @property
    def omega(self):
        return 2.0 * pi / self.p.period

    @property
    def Omega(self):
        if self.p.shape != 'circle' or self.p.circle_period <= 0.0:
            return 0.0
        return 2.0 * pi / self.p.circle_period

    @property
    def s_dir(self):
        return 1.0 if self.p.ccw else -1.0

    @property
    def wave_rate_tl(self):
        return self.omega - self.p.k_wave * self.Omega

    def _clock(self, d):
        if self.sync is not None and self.phase != 'HOLD':
            return self.tl[d], self.rate[d]
        return self.t_L, self.sigma

    def ref(self, d) -> Ref:
        p = self.p
        task = self.phase == 'TASK'
        t_L, sigma = self._clock(d)
        if p.shape == 'circle':
            r, psi0 = self.polar[d]
            psi = psi0 + self.s_dir * self.Omega * t_L
            th_dot = self.Omega * (sigma if task else 0.0)
            th_ddot = self.Omega * (self.ramp_rate if task else 0.0)
            c, sn, sd = cos(psi), sin(psi), self.s_dir
            x, y = p.centre[0] + r * c, p.centre[1] + r * sn
            vx, vy = -sd * r * th_dot * sn, sd * r * th_dot * c
            ax = -r * th_dot * th_dot * c - sd * r * th_ddot * sn
            ay = -r * th_dot * th_dot * sn + sd * r * th_ddot * c
            beta = self.omega * t_L - p.k_wave * self.s_dir * psi
        else:
            x, y = self.slots[d]
            vx = vy = ax = ay = 0.0
            beta = self.omega * t_L - self.index[d] * p.phase_step_deg * pi / 180.0
        if not task:
            return Ref(x, y, p.z0, vx, vy, 0.0, ax, ay, 0.0)
        w = self.wave_rate_tl * sigma
        a = p.amp * self.ramp
        a_dot = p.amp * self.ramp_rate
        return Ref(x, y, p.z0 + a * sin(beta), vx, vy,
                   a_dot * sin(beta) + a * w * cos(beta), ax, ay,
                   2.0 * a_dot * w * cos(beta) - a * w * w * sin(beta))

    def error3(self, d, pos):
        r = self.ref(d)
        return sqrt((pos[0] - r.x) ** 2 + (pos[1] - r.y) ** 2 + (pos[2] - r.z) ** 2)

    def step(self, dt, positions: Dict[str, Tuple[float, float, float]]):
        p = self.p
        errs = {d: self.error3(d, positions[d]) for d in self.ids if positions.get(d) is not None}
        self.e_max = max(errs.values()) if errs else 0.0
        self.min_dist = self._min_pair_distance(positions)

        if self.phase == 'HOLD':
            have = [d for d in self.ids if positions.get(d) is not None]
            exy = max((hypot(positions[d][0] - self.ref(d).x, positions[d][1] - self.ref(d).y)
                       for d in have), default=float('inf'))
            ez = max((abs(positions[d][2] - p.z0) for d in have), default=float('inf'))
            self.hold_err = (exy, ez)
            ok = len(have) == len(self.ids) and exy < p.align_tol and ez < p.z_tol
            self._settled = self._settled + dt if ok else 0.0
            if self._settled >= p.settle_time:
                self.phase, self.t_task, self.t_L, self._decel = 'TASK', 0.0, 0.0, False
                if self.sync is not None:
                    self.sync.reset(0.0, 0.0)
                    self.tl = {d: 0.0 for d in self.ids}
                    self.rate = {d: 0.0 for d in self.ids}
            return
        if self.phase != 'TASK':
            return
        self.t_task += dt
        if not self._decel and self.t_L >= p.duration - 0.5 * p.ramp_time:
            self._decel, self._t_dec = True, self.t_task
        prev = self.ramp
        if self._decel:
            self.ramp = max(0.0, 1.0 - (self.t_task - self._t_dec) / p.ramp_time)
        else:
            self.ramp = min(1.0, self.t_task / p.ramp_time)
        self.ramp_rate = (self.ramp - prev) / dt if dt > 0 else 0.0
        self.paused_sep = self.min_dist < p.min_sep
        if self.sync is not None:
            self._step_tcpf(dt, positions)
        else:
            self.sigma = 0.0 if self.paused_sep else max(self.ramp, 0.02) / (1.0 + p.k_sigma * self.e_max)
            self.t_L += self.sigma * dt
        if self._decel and self.ramp <= 0.0:
            self.phase, self.sigma, self.ramp, self.ramp_rate = 'DONE', 0.0, 0.0, 0.0

    def path(self, d, t_L):
        p = self.p
        a, wr = p.amp * self.ramp, self.wave_rate_tl
        if p.shape == 'circle':
            r, psi0 = self.polar[d]
            sO = self.s_dir * self.Omega
            psi = psi0 + sO * t_L
            beta = self.omega * t_L - p.k_wave * self.s_dir * psi
            c, sn = cos(psi), sin(psi)
            pos = (p.centre[0] + r * c, p.centre[1] + r * sn, p.z0 + a * sin(beta))
            dp = (-r * sO * sn, r * sO * c, a * wr * cos(beta))
            d2p = (-r * sO * sO * c, -r * sO * sO * sn, -a * wr * wr * sin(beta))
        else:
            x, y = self.slots[d]
            beta = self.omega * t_L - self.index[d] * p.phase_step_deg * pi / 180.0
            pos = (x, y, p.z0 + a * sin(beta))
            dp = (0.0, 0.0, a * wr * cos(beta))
            d2p = (0.0, 0.0, -a * wr * wr * sin(beta))
        return pos, dp, d2p

    def _step_tcpf(self, dt, positions):
        fns = [(lambda g, d=d: self.path(d, g)) for d in self.ids]
        pts = [positions.get(d) for d in self.ids]
        for k, d in enumerate(self.ids):
            self.sync.set_active(k, pts[k] is not None)
        cmds = self.sync.step(max(dt, 1e-6), fns, pts, held=self.paused_sep,
                              gamma_dot_nom=max(self.ramp, 0.02))
        for d, c in zip(self.ids, cmds):
            self.tl[d], self.rate[d], self.alpha[d] = c.gamma, c.gamma_dot, c.alpha_bar
        slow = min(self.ids, key=lambda d: self.tl[d])
        self.t_L, self.sigma = self.tl[slow], self.rate[slow]
        self.spread = max(self.tl.values()) - min(self.tl.values())

    def _min_pair_distance(self, positions):
        pts = [positions[d] for d in self.ids if positions.get(d) is not None]
        best = float('inf')
        for a in range(len(pts)):
            for b in range(a + 1, len(pts)):
                best = min(best, sqrt(sum((pts[a][c] - pts[b][c]) ** 2 for c in range(3))))
        return best


def stretch_period(p: WaveParams, max_descent: float, margin: float = 0.9) -> float:
    t_min = 2.0 * pi * p.amp / (margin * max_descent) if max_descent > 0 else p.period
    return max(p.period, t_min * (1.0 + 1e-6))


def validate(p: WaveParams, slots: Dict[str, Tuple[float, float]], index: Dict[str, int] = None,
             max_descent: float = 0.30, z_floor: float = 0.30, z_ceiling: float = 1.5,
             xy_speed: float = 0.5, view_half: Tuple[float, float] = None,
             view_margin: float = 0.08) -> List[str]:
    probs = []
    if p.z0 - p.amp < z_floor:
        probs.append(f'lowest wave point {p.z0 - p.amp:.2f} m is under {z_floor} m')
    if p.z0 + p.amp > z_ceiling:
        probs.append(f'highest wave point {p.z0 + p.amp:.2f} m is over {z_ceiling} m')
    T = WaveLeader(replace(p, clock='leader'), slots, index)
    T.phase, T.sigma, T.ramp = 'TASK', 1.0, 1.0
    vz = p.amp * abs(T.wave_rate_tl)
    if vz > 0.9 * max_descent:
        probs.append(f'wave needs {vz:.2f} m/s vertical, ALT_HOLD descent limit {max_descent} m/s')
    if p.shape == 'circle':
        v_ring = max(r for r, _ in T.polar.values()) * T.Omega
        if v_ring > 0.8 * xy_speed:
            probs.append(f'ring speed {v_ring:.2f} m/s over 80% of {xy_speed} m/s')
        if view_half is not None:
            r_max = max(r for r, _ in T.polar.values())
            fit = min(view_half[0] - abs(p.centre[0]), view_half[1] - abs(p.centre[1])) - view_margin
            if r_max > fit:
                probs.append(f'ring r = {r_max:.3f} m leaves the camera view (+-{view_half[0]:.2f} x '
                             f'+-{view_half[1]:.2f} m at the top of the wave, margin {view_margin} m): '
                             f'max radius {fit:.3f} m')
    if p.shape == 'circle':
        horizon = max(p.period, p.circle_period, 2.0 * pi / max(abs(T.wave_rate_tl), 1e-3))
    else:
        horizon = p.period
    ids = sorted(slots)
    for k in range(int(horizon / 0.05) + 1):
        T.t_L = k * 0.05
        pts = [T.ref(d).pos for d in ids]
        for a in range(len(pts)):
            for b in range(a + 1, len(pts)):
                dd = sqrt(sum((pts[a][c] - pts[b][c]) ** 2 for c in range(3)))
                if dd < p.min_sep + 0.05:
                    probs.append(f'{ids[a]} and {ids[b]} get {dd:.2f} m apart at t_L={T.t_L:.1f} s')
                    return probs
    return probs


def separation_guard(refs: Dict[str, Ref], pos: Dict[str, Tuple[float, float, float]], d_guard: float,
                     push: float = 1.0, max_shift: float = 0.15):
    out = dict(refs)
    close = []
    if d_guard <= 0.0:
        return out, close
    names = [n for n in refs if pos.get(n) is not None]
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            dx, dy = pos[a][0] - pos[b][0], pos[a][1] - pos[b][1]
            d = hypot(dx, dy)
            if d >= d_guard or d < 1e-6:
                continue
            close.append((a, b, d))
            nx, ny = dx / d, dy / d
            s = min(max_shift, 0.5 * push * (d_guard - d))
            for k, sx, sy in ((a, nx, ny), (b, -nx, -ny)):
                r = out[k]
                vn, an = r.vx * sx + r.vy * sy, r.ax * sx + r.ay * sy
                vx, vy = (r.vx - vn * sx, r.vy - vn * sy) if vn < 0.0 else (r.vx, r.vy)
                ax, ay = (r.ax - an * sx, r.ay - an * sy) if an < 0.0 else (r.ax, r.ay)
                out[k] = replace(r, x=r.x + s * sx, y=r.y + s * sy, vx=vx, vy=vy, ax=ax, ay=ay)
    return out, close
