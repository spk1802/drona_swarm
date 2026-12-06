from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

import numpy as np
import osqp
import scipy.sparse as sp
from scipy.optimize import linear_sum_assignment


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def sat(x, lim):
    return np.clip(x, -lim, lim)


@dataclass
class VFConfig:
    formation: str = 'line'
    points: tuple = ()
    center: tuple = (0.0, 0.0)
    z0: float = 0.9
    line_dir: tuple = (0.0, 1.0)
    delta: float = 0.6
    line_order: tuple = ()
    radius: float | None = None
    lift_z: float = 0.35
    lift_tol: float = 0.03
    lift_through: bool = True
    V_c: float = 0.25
    k_e: float = 4.0
    k_s: float = 1.0
    V_t: float = 0.25
    k_phi: float = 1.0
    k_z: float = 1.5
    V_z: float = 0.3
    v_tot: float = 0.3
    a_max: float = 0.6
    circle_field: str = 'atan'
    Cc: float = 8.0
    k_sigma: float = 0.0
    theta0: float = 0.0
    thetadot_L: float = 0.0


@dataclass
class CBFConfig:
    R_phys: float = 0.116
    margin: float = 0.12
    gamma: float = 3.0
    gamma_box: float = 2.0
    v_max: float = 0.3
    v_max_z: float | None = None
    box: tuple = (0.739, 1.377)
    z_max: float = 1.384
    box_on: bool = True
    cbf_order: int = 1
    tau_v: float = 0.35
    k1: float = 3.0
    k2: float = 3.0
    eps: float = 1e-5
    deadlock_v: float = 0.02
    deadlock_t: float = 1.0
    deadlock_dist: float = 0.05
    deadlock_rot: float = math.radians(30.0)
    deadlock_clear_v: float = 0.05

    @property
    def d_s(self):
        return 2 * self.R_phys + self.margin


def circle_radius(cfg: VFConfig, n: int) -> float:
    return cfg.radius if cfg.radius is not None else cfg.delta / (2 * math.sin(math.pi / max(n, 2)))


def line_frame(cfg: VFConfig):
    t = np.asarray(cfg.line_dir, float)
    t = t / np.linalg.norm(t)
    return t, np.array([-t[1], t[0]])


def assign_line_slots(P, cfg: VFConfig):
    t, _ = line_frame(cfg)
    n = len(P)
    s = (P[:, :2] - np.asarray(cfg.center)) @ t
    s_slots = (np.arange(n) - (n - 1) / 2.0) * cfg.delta
    out = np.empty(n)
    out[np.argsort(s, kind='stable')] = s_slots
    return out


def fixed_line_slots(n, cfg: VFConfig):
    order = [int(k) for k in cfg.line_order]
    if sorted(order) != list(range(n)):
        raise ValueError(f'line_order {order} is not a permutation of 0..{n - 1}')
    return ((np.asarray(order, float) - (n - 1) / 2.0) * cfg.delta)


def assign_circle_slots(P, cfg: VFConfig):
    n = len(P)
    c = np.asarray(cfg.center, float)
    r = circle_radius(cfg, n)
    phi = cfg.theta0 + 2 * np.pi * np.arange(n) / n
    S = c + r * np.stack([np.cos(phi), np.sin(phi)], 1)
    cost = np.linalg.norm(np.asarray(P, float)[:, None, :2] - S[None, :, :], axis=2)
    _, col = linear_sum_assignment(cost)
    return col


def slot_positions(cfg: VFConfig, slots, n, t=0.0):
    c = np.asarray(cfg.center, float)
    if cfg.formation == 'points':
        xy = np.asarray(cfg.points, float).reshape(-1, 2)[np.asarray(slots)]
    elif cfg.formation == 'line':
        tt, _ = line_frame(cfg)
        xy = c + np.asarray(slots)[:, None] * tt
    else:
        r = circle_radius(cfg, n)
        phi = cfg.theta0 + cfg.thetadot_L * t + 2 * np.pi * np.asarray(slots) / n
        xy = c + r * np.stack([np.cos(phi), np.sin(phi)], 1)
    return np.column_stack([xy, np.full(n, cfg.z0)])


def vf_line(P, s_slot, cfg: VFConfig):
    t, nh = line_frame(cfg)
    q = P[:, :2] - np.asarray(cfg.center)
    e = q @ nh
    s = q @ t
    v_n = -cfg.V_c * (2 / np.pi) * np.arctan(cfg.k_e * e)
    v_t = sat(cfg.k_s * (s_slot - s), cfg.V_t)
    if cfg.k_sigma > 0:
        v_t = v_t / (1 + cfg.k_sigma * np.abs(e).max())
    v_z = sat(cfg.k_z * (cfg.z0 - P[:, 2]), cfg.V_z)
    V = np.column_stack([v_t[:, None] * t + v_n[:, None] * nh, v_z])
    return _cap(V, cfg.v_tot), e


def vf_circle(P, k_slot, cfg: VFConfig, t=0.0):
    n = len(P)
    r = circle_radius(cfg, n)
    q = P[:, :2] - np.asarray(cfg.center)
    d = np.linalg.norm(q, axis=1)
    gam = np.arctan2(q[:, 1], q[:, 0])
    er = np.where(d > 1e-6, 1.0, 0.0)[:, None] * np.stack([np.cos(gam), np.sin(gam)], 1)
    et = np.stack([-np.sin(gam), np.cos(gam)], 1)
    e = d - r
    if cfg.circle_field == 'arccos':
        u = np.exp(-cfg.Cc * np.abs(e))
        chi_rel = np.where(d <= r, np.arccos(1 - u), np.pi - np.arccos(1 - u))
        v_r = cfg.V_c * np.cos(chi_rel)
    else:
        v_r = -cfg.V_c * (2 / np.pi) * np.arctan(cfg.k_e * e)
    phi_star = cfg.theta0 + cfg.thetadot_L * t + 2 * np.pi * np.asarray(k_slot) / n
    v_t = r * cfg.thetadot_L + cfg.k_phi * r * wrap(phi_star - gam)
    v_t = sat(v_t, cfg.V_t)
    if cfg.k_sigma > 0:
        v_t = v_t / (1 + cfg.k_sigma * np.abs(e).max())
    v_z = sat(cfg.k_z * (cfg.z0 - P[:, 2]), cfg.V_z)
    V = np.column_stack([v_r[:, None] * er + v_t[:, None] * et, v_z])
    return _cap(V, cfg.v_tot), e


def vf_points(P, slots, cfg: VFConfig):
    G = slot_positions(cfg, slots, len(P))
    e = G[:, :2] - P[:, :2]
    d = np.linalg.norm(e, axis=1)
    sp_ = np.minimum(cfg.k_s * d, cfg.V_c)
    v_xy = e * (sp_ / np.maximum(d, 1e-9))[:, None]
    v_z = sat(cfg.k_z * (cfg.z0 - P[:, 2]), cfg.V_z)
    return _cap(np.column_stack([v_xy, v_z]), cfg.v_tot), d


def _cap(V, vmax):
    n = np.linalg.norm(V, axis=1, keepdims=True)
    return V * np.minimum(1.0, vmax / np.maximum(n, 1e-12))


def rot_z(V, ang):
    c, s = math.cos(ang), math.sin(ang)
    out = V.copy()
    out[..., 0] = c * V[..., 0] - s * V[..., 1]
    out[..., 1] = s * V[..., 0] + c * V[..., 1]
    return out


class CBFFilter:

    def __init__(self, n, cfg: CBFConfig):
        self.n, self.cfg = n, cfg
        self.iu = np.triu_indices(n, 1)
        self.m_pair = len(self.iu[0])
        rows, cols, vals = [], [], []
        for k, (i, j) in enumerate(zip(*self.iu)):
            rows += [k] * 6
            cols += [3 * i, 3 * i + 1, 3 * i + 2, 3 * j, 3 * j + 1, 3 * j + 2]
            vals += [1.0] * 6
        r0 = self.m_pair
        for i in range(n):
            for f, (a, sgn) in enumerate(((0, -1.0), (0, 1.0), (1, -1.0), (1, 1.0), (2, -1.0))):
                rows.append(r0 + 5 * i + f)
                cols.append(3 * i + a)
                vals.append(sgn)
        r1 = r0 + 5 * n
        rows += list(range(r1, r1 + 3 * n))
        cols += list(range(3 * n))
        vals += [1.0] * (3 * n)
        self.m = r1 + 3 * n
        nnz = len(rows)
        tag = sp.csc_matrix((np.arange(nnz) + 1.0, (rows, cols)), shape=(self.m, 3 * n))
        perm = tag.data.astype(int) - 1
        where = np.empty(nnz, int)
        where[perm] = np.arange(nnz)
        self._pair_idx = where[:6 * self.m_pair]
        self._A_data = np.asarray(vals)[perm]
        self._A = sp.csc_matrix((self._A_data.copy(), tag.indices, tag.indptr), shape=tag.shape)
        self._prob = osqp.OSQP()
        self._prob.setup(P=sp.identity(3 * n, format='csc') * 2.0, q=np.zeros(3 * n), A=self._A,
                         l=-np.ones(self.m), u=np.ones(self.m), verbose=False, eps_abs=cfg.eps,
                         eps_rel=cfg.eps, polishing=False, warm_starting=True, max_iter=4000)
        self.infeasible = 0

    def rows(self, P, Vm=None):
        c = self.cfg
        i, j = self.iu
        dp = P[i] - P[j]
        h = (dp * dp).sum(1) - c.d_s ** 2
        if c.cbf_order == 2 and Vm is not None:
            dv = Vm[i] - Vm[j]
            hd = 2 * (dp * dv).sum(1)
            k1, k2, tau = c.k1, c.k2, c.tau_v
            coef = 2.0 / tau
            lb_pair = -2 * (dv * dv).sum(1) + coef * (dp * dv).sum(1) - (k1 + k2) * hd - k1 * k2 * h
            Ap = np.hstack([coef * dp, -coef * dp])
        else:
            lb_pair = -c.gamma * h
            Ap = np.hstack([2 * dp, -2 * dp])
        bx, by = c.box
        gb = c.gamma_box
        hf = np.column_stack([bx - P[:, 0], bx + P[:, 0], by - P[:, 1], by + P[:, 1], c.z_max - P[:, 2]])
        lb_face = -gb * hf
        if not c.box_on:
            lb_face[:, :4] = -np.inf
        lb_face = lb_face.ravel()
        return Ap, lb_pair, lb_face

    def solve(self, P, V_ref, Vm=None):
        c = self.cfg
        t0 = time.perf_counter()
        Ap, lb_pair, lb_face = self.rows(P, Vm)
        self._A_data[self._pair_idx.ravel()] = Ap.ravel()
        v_lim = np.tile([c.v_max, c.v_max, c.v_max if c.v_max_z is None else c.v_max_z], self.n)
        lo = np.concatenate([lb_pair, lb_face, -v_lim])
        hi = np.concatenate([np.full(self.m_pair + 5 * self.n, np.inf), v_lim])
        self._prob.update(q=-2.0 * V_ref.ravel(), Ax=self._A_data, l=lo, u=hi)
        res = self._prob.solve(raise_error=False)
        dt = time.perf_counter() - t0
        ok = res.info.status_val in (osqp.SolverStatus.OSQP_SOLVED, osqp.SolverStatus.OSQP_SOLVED_INACCURATE)
        if not ok or res.x is None or not np.all(np.isfinite(res.x)):
            self.infeasible += 1
            return np.zeros_like(V_ref), False, dt, 0
        v = res.x.reshape(-1, 3)
        lhs = (Ap * np.hstack([v[self.iu[0]], v[self.iu[1]]])).sum(1)
        act = int(np.sum(np.abs(lhs - lb_pair) < 1e-4))
        return v, True, dt, act


class Carrot:

    def __init__(self, P0, dt, a_tau=0.15, reset_dist=0.15, a_max=1.0):
        self.p = np.array(P0, float)
        self.v = np.zeros_like(self.p)
        self.a = np.zeros_like(self.p)
        self.dt, self.a_tau, self.reset_dist, self.a_max = dt, a_tau, reset_dist, a_max
        self.resets = 0

    def step(self, v_safe, P_meas, dt=None, can_reset=None):
        dt = self.dt if dt is None else dt
        v_safe = np.asarray(v_safe, float)
        dist = np.linalg.norm(self.p - P_meas, axis=1)
        far = dist > self.reset_dist
        if can_reset is not None:
            far &= np.asarray(can_reset, bool)
        if far.any():
            self.p[far] = P_meas[far]
            self.resets += int(far.sum())
        a_raw = (v_safe - self.v) / dt
        alpha = dt / (self.a_tau + dt)
        self.a = np.clip(self.a + alpha * (a_raw - self.a), -self.a_max, self.a_max)
        self.v = v_safe.copy()
        self.p = self.p + v_safe * dt
        return self.p.copy(), self.v.copy(), self.a.copy()


@dataclass
class AssemblyStats:
    qp_times: list = field(default_factory=list)
    infeasible: int = 0
    deadlocks: int = 0
    deadlock_ticks: int = 0


class VFCBFAssembly:

    def __init__(self, n, vf: VFConfig, cbf: CBFConfig, dt=0.02):
        self.n, self.vf, self.cbf, self.dt = n, vf, cbf, dt
        self.filter = CBFFilter(n, cbf)
        self.stage = 'A'
        self.slots = None
        self.t = 0.0
        self.t_B = None
        self.slow_t = np.zeros(n)
        self.perturb = np.zeros(n, bool)
        self.fast_t = np.zeros(n)
        self.V_prev = np.zeros((n, 3))
        self.stats = AssemblyStats()
        self.n_active = 0

    def goals(self):
        if self.slots is None:
            return None
        return slot_positions(self.vf, self.slots, self.n, self.t - (self.t_B or 0.0))

    def field(self, P):
        vf = self.vf
        if self.stage == 'A':
            V = np.zeros((self.n, 3))
            V[:, 2] = sat(vf.k_z * ((vf.z0 if vf.lift_through else vf.lift_z) - P[:, 2]), vf.V_z)
            return V
        tl = self.t - self.t_B
        if vf.formation == 'line':
            return vf_line(P, self.slots, vf)[0]
        if vf.formation == 'points':
            return vf_points(P, self.slots, vf)[0]
        return vf_circle(P, self.slots, vf, tl)[0]

    def step(self, P, Vm=None, P_field=None, dt=None):
        vf, c = self.vf, self.cbf
        if dt is not None:
            self.dt = dt
        self.t += self.dt
        if self.stage == 'A' and np.all(P[:, 2] >= vf.lift_z - vf.lift_tol):
            self.stage = 'B'
            self.t_B = self.t
            if vf.formation == 'points':
                self.slots = np.arange(self.n)
            else:
                if vf.formation == 'line':
                    self.slots = fixed_line_slots(self.n, vf) if vf.line_order else assign_line_slots(P, vf)
                else:
                    self.slots = assign_circle_slots(P, vf)
        V_ref = self.field(P if P_field is None else P_field)
        if vf.a_max > 0 and self.stage == 'B':
            dV = V_ref - self.V_prev
            nrm = np.linalg.norm(dV, axis=1, keepdims=True)
            V_ref = self.V_prev + dV * np.minimum(1.0, vf.a_max * self.dt / np.maximum(nrm, 1e-12))
        self.V_prev = V_ref.copy()
        if self.perturb.any():
            V_ref[self.perturb] = rot_z(V_ref[self.perturb], c.deadlock_rot)
        v, ok, tq, self.n_active = self.filter.solve(P, V_ref, Vm)
        self.stats.qp_times.append(tq)
        if not ok:
            self.stats.infeasible += 1
        if self.stage == 'B':
            Pg = P if P_field is None else P_field
            far = np.linalg.norm(Pg - self.goals(), axis=1) > c.deadlock_dist
            sp_ = np.linalg.norm(v, axis=1)
            slow = (sp_ < c.deadlock_v) & far
            self.slow_t = np.where(slow, self.slow_t + self.dt, 0.0)
            new = (self.slow_t > c.deadlock_t) & ~self.perturb
            if new.any():
                self.stats.deadlocks += int(new.sum())
                self.perturb |= new
            self.fast_t = np.where(self.perturb & (sp_ > c.deadlock_clear_v), self.fast_t + self.dt, 0.0)
            clear = self.perturb & ((self.fast_t > 0.5) | ~far)
            self.perturb &= ~clear
            self.stats.deadlock_ticks += int(self.perturb.sum())
        return v
