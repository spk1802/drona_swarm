#!/usr/bin/env python3
"""
swarm_dynamic.py -- the same take-off -> line mission, but executed step by step
with position noise and live re-planning.

Model (still no controller)
---------------------------
Each airborne drone's actual position = reference + drift. The drift is a random,
slowly wandering offset in x, y and z (an Ornstein-Uhlenbeck process: noise_std
per axis, correlation time noise_tau). Drones on the ground or in a pause do not drift.

Re-planning rules
-----------------
* Any airborne drone more than drift_threshold (7.5 cm) from its reference
  -> re-plan the current leg from the drones' ACTUAL positions (drift reset to 0):
     - SCP leg:  SCP again from the current positions AND velocities, same goals.
     - CAPT leg: if the CAPT condition still holds at the actual positions, CAPT again
                 (same goals, speed carried over so the motion stays smooth).
                 If it is broken: print an error and, WITHOUT stopping, SCP (starting
                 from the current velocities) to an intermediate formation where every
                 drone has moved further along ITS ORIGINAL CAPT direction until the
                 condition holds again, then switch back to CAPT. If no such formation
                 exists, SCP the rest of the way to the line.
     - Straight vertical-lift leg: same check; if broken, SCP to its targets (no stop).
* Every new CAPT leg (also the first one) checks the condition before it starts.

The condition
-------------
On the ground (deciding CAPT-from-the-ground vs. staged take-off): the CAPT paper's
rule, all starts and goals >= 2*sqrt(2)*R_eff apart.
In flight (any drone airborne): every pair must stay >= 2*R_eff apart along the actual
straight-line CAPT paths from the current positions to the goals.

Run
---
    python swarm_dynamic.py                 # plots + gif of a random run
    python swarm_dynamic.py --seed 4        # a specific layout (noise follows the seed too)
    python swarm_dynamic.py --noise 0       # no noise -> no re-planning at all
    python swarm_dynamic.py --wave          # travelling sine wave along the line / around the circle at the end
    python swarm_dynamic.py --wave --land   # ... then land straight down (CAPT, or SCP if the spots are close)
"""

from __future__ import annotations

import argparse
import math
import time
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

try:
    from . import swarm_line_sim as sls
    from .swarm_line_sim import capt_assign, min_pair_dist, straight_line_duration
except ImportError:
    import swarm_line_sim as sls
    from swarm_line_sim import capt_assign, min_pair_dist, straight_line_duration


@dataclass
class DynConfig(sls.Config):
    noise_std: float = 0.03
    noise_tau: float = 2.0
    drift_threshold: float = 0.075
    violation_pause: float = 0.0
    spacing_margin: float = 0.075
    brake_time: float = 0.3
    recovery_step: float = 0.05
    max_recoveries: int = 6
    airborne_z: float = 0.02
    dt: float = 0.01
    scp_replan_h: float = 0.2
    t_max: float = 180.0

    wave: bool = False
    wave_amplitude: float = 0.25
    wave_period: float = 4.0
    wave_wavelength: float | None = None
    wave_cycles: float = 3.0
    wave_ramp: float = 2.0
    wave_settle: float = 1.0
    wave_min_z: float = 0.30
    wave_revolutions: float = 0.0

    land: bool = False


class Leg:
    frozen = False

    def __init__(self, name, spec, T):
        self.name, self.spec, self.T = name, spec, T

    def ref(self, tau):
        raise NotImplementedError


class HoldLeg(Leg):
    frozen = True

    def __init__(self, name, x, T):
        super().__init__(name, None, T)
        self.x = x.copy()

    def ref(self, tau):
        z = np.zeros_like(self.x)
        return self.x, z, z


def quintic_coeffs(T, v0=0.0, a0=0.0):
    """beta(t) on [0, T]: beta(0)=0, beta'(0)=v0, beta''(0)=a0, beta(T)=1, beta'(T)=beta''(T)=0."""
    A = np.array([[T**3, T**4, T**5],
                  [3 * T**2, 4 * T**3, 5 * T**4],
                  [6 * T, 12 * T**2, 20 * T**3]])
    b = np.array([1 - v0 * T - 0.5 * a0 * T**2, -v0 - a0 * T, -a0])
    c3, c4, c5 = np.linalg.solve(A, b)
    return np.array([0.0, v0, a0 / 2, c3, c4, c5])


class BetaLeg(Leg):
    """CAPT-style: straight lines, one shared time scaling beta(t), 0 -> 1 monotonic."""

    def __init__(self, name, spec, starts, goals, cfg, v0=0.0, a0=0.0, T_target=None):
        self.s, self.g = starts.copy(), goals.copy()
        D = self.g - self.s
        T_min = straight_line_duration(np.linalg.norm(D, axis=1).max(), cfg)
        cands = []
        if T_target is not None:
            cands += [(max(T_target, 0.3) * f, v0, a0) for f in (1.0, 1.2, 1.5, 2.0, 3.0)]
        cands += [(T_min * f, 0.0, 0.0) for f in (1.0, 1.3, 2.0)]
        dmax = np.abs(D).max() + 1e-12
        for T, vv, aa in cands:
            c = quintic_coeffs(T, vv, aa)
            ts = np.linspace(0, T, 400)
            b, db, ddb, dddb = (np.polyval(np.polyder(c[::-1], m), ts) for m in range(4))
            ok = (db.min() >= -1e-6 and b.max() <= 1 + 1e-6
                  and np.abs(db).max() * dmax <= cfg.v_max * 1.001
                  and np.abs(ddb).max() * dmax <= cfg.a_max * 1.001
                  and np.abs(dddb).max() * dmax <= cfg.j_max * 1.001)
            if ok:
                break
        super().__init__(name, spec, T)
        self.c = c[::-1]

    def beta(self, tau, m=0):
        tau = min(max(tau, 0.0), self.T)
        return np.polyval(np.polyder(self.c, m), tau) if m else np.polyval(self.c, tau)

    def ref(self, tau):
        D = self.g - self.s
        if tau >= self.T:
            z = np.zeros_like(D)
            return self.g.copy(), z, z
        return self.s + self.beta(tau) * D, self.beta(tau, 1) * D, self.beta(tau, 2) * D


class ScpLeg(Leg):
    """SCP trajectory for the drones in idx; everyone else holds position."""

    def __init__(self, name, spec, x_all, idx, p, v, a, h):
        K = a.shape[1]
        super().__init__(name, spec, K * h)
        self.x, self.idx, self.p, self.v, self.a, self.h = x_all.copy(), np.asarray(idx), p, v, a, h

    def ref(self, tau):
        P = self.x.copy()
        V = np.zeros_like(P)
        A = np.zeros_like(P)
        K = self.a.shape[1]
        if tau >= self.T:
            P[self.idx] = self.p[:, K]
            return P, V, A
        k = min(int(tau / self.h), K - 1)
        s = tau - k * self.h
        P[self.idx] = self.p[:, k] + self.v[:, k] * s + 0.5 * self.a[:, k] * s**2
        V[self.idx] = self.v[:, k] + self.a[:, k] * s
        A[self.idx] = self.a[:, k]
        return P, V, A


def _smooth(u, m=0):
    """Quintic smoothstep 10u^3 - 15u^4 + 6u^5 on [0, 1] (zero vel / acc at both ends) and its
    derivatives with respect to u; constant outside [0, 1]."""
    if u <= 0.0 or u >= 1.0:
        return (1.0 if u >= 1.0 else 0.0) if m == 0 else 0.0
    if m == 0:
        return u**3 * (10 - 15 * u + 6 * u**2)
    if m == 1:
        return 30 * u**2 * (1 - u) ** 2
    return 60 * u * (1 - u) * (1 - 2 * u)


class WaveLeg(Leg):
    """Travelling sine wave along the line or around the circle: every drone moves only vertically,
    z_i = base_z + A env(tw) sin(w tw - k s_i), tw = wave time. env ramps 0 -> 1 -> 0 smoothly,
    so the wave starts and ends with the drones at rest on their slots. `offset` (actual minus
    reference when the leg starts) fades out over `settle` seconds, so the reference starts
    exactly where the drones are (used at the start and after a drift re-plan)."""

    def __init__(self, name, spec, base, s, A, period, k, T_wave, ramp, settle, t0=0.0, offset=None,
                 center=None, phi_total=0.0):
        self.base, self.s = base.copy(), s.copy()
        self.center = None if center is None else np.asarray(center, float).copy()
        self.phi_total = float(phi_total)
        self.A, self.w, self.k = A, 2 * math.pi / period, k
        self.T_wave, self.ramp, self.settle, self.t0 = T_wave, ramp, settle, t0
        self.offset = np.zeros_like(base) if offset is None else offset.copy()
        super().__init__(name, spec, T_wave - t0)

    def _env(self, tw, m=0):
        r, T = self.ramp, self.T_wave
        up, down = _smooth(tw / r), 1.0 - _smooth((tw - (T - r)) / r)
        if m == 0:
            return up * down
        dup, ddown = _smooth(tw / r, 1) / r, -_smooth((tw - (T - r)) / r, 1) / r
        if m == 1:
            return dup * down + up * ddown
        return (_smooth(tw / r, 2) / r**2 * down + 2 * dup * ddown
                - up * _smooth((tw - (T - r)) / r, 2) / r**2)

    def wave_ref(self, tw):
        """Reference without the offset at wave time tw."""
        tw = min(max(tw, 0.0), self.T_wave)
        ph = self.w * tw - self.k * self.s
        sn, cs = np.sin(ph), np.cos(ph)
        e, de, dde = self._env(tw), self._env(tw, 1), self._env(tw, 2)
        P, V, A = self.base.copy(), np.zeros_like(self.base), np.zeros_like(self.base)
        if self.center is not None and self.phi_total != 0.0:
            u = tw / self.T_wave
            phi = self.phi_total * _smooth(u)
            dphi = self.phi_total * _smooth(u, 1) / self.T_wave
            ddphi = self.phi_total * _smooth(u, 2) / self.T_wave**2
            c, sn_, cs_ = self.center, math.sin(phi), math.cos(phi)
            b = self.base[:, :2] - c[:2]
            rb = np.stack([cs_ * b[:, 0] - sn_ * b[:, 1], sn_ * b[:, 0] + cs_ * b[:, 1]], axis=1)
            jrb = np.stack([-rb[:, 1], rb[:, 0]], axis=1)
            P[:, :2] = c[:2] + rb
            V[:, :2] = dphi * jrb
            A[:, :2] = ddphi * jrb - dphi**2 * rb
        P[:, 2] += self.A * e * sn
        V[:, 2] = self.A * (de * sn + e * self.w * cs)
        A[:, 2] = self.A * (dde * sn + 2 * de * self.w * cs - e * self.w**2 * sn)
        return P, V, A

    def ref(self, tau):
        P, V, A = self.wave_ref(self.t0 + tau)
        u = tau / self.settle
        P = P + self.offset * (1.0 - _smooth(u))
        V = V - self.offset * _smooth(u, 1) / self.settle
        A = A - self.offset * _smooth(u, 2) / self.settle**2
        return P, V, A


def path_min_separation(x, goals):
    """Closest any pair gets if every drone flies a straight line x_i -> goals_i with
    one shared time scaling (CAPT). Returns (min distance, i, j)."""
    n = len(x)
    if n < 2:
        return math.inf, 0, 0
    i, j = np.triu_indices(n, 1)
    r0 = x[i] - x[j]
    d = (goals[i] - goals[j]) - r0
    s = np.clip(-(r0 * d).sum(1) / np.maximum((d * d).sum(1), 1e-12), 0, 1)
    m = np.linalg.norm(r0 + s[:, None] * d, axis=1)
    k = int(m.argmin())
    return m[k], i[k], j[k]


def in_flight(x, cfg):
    return bool((x[:, 2] > cfg.airborne_z).any())


def capt_condition(x, goals, cfg: DynConfig, margin: float = 0.0):
    """Returns (ok, message).
    In flight: every pair >= 2 R_eff (+margin) along the straight CAPT paths.
    On the ground: the paper's rule, starts and goals >= 2 sqrt(2) R_eff apart."""
    if in_flight(x, cfg):
        m, i, j = path_min_separation(x, goals)
        return m >= cfg.d_safe + margin - 1e-9, (f"drones {i} and {j} would pass {m * 100:.1f} cm apart "
                                                 f"< 2R_eff = {cfg.d_safe * 100:.1f} cm")
    sx, sg = min_pair_dist(x), min_pair_dist(goals)
    if sx < cfg.d_capt - 1e-9:
        D = sls.pair_dists(x) + np.eye(len(x)) * 1e9
        i, j = np.unravel_index(D.argmin(), D.shape)
        return False, (f"drones {i} and {j} are {sx * 100:.1f} cm apart "
                       f"< 2*sqrt(2)*R_eff = {cfg.d_capt * 100:.1f} cm")
    if sg < cfg.d_capt - 1e-9:
        return False, f"goal spacing {sg * 100:.1f} cm < {cfg.d_capt * 100:.1f} cm"
    return True, ""


def recovery_layout(x, goals, u, cfg: DynConfig):
    """Move every drone forward along its ORIGINAL CAPT direction u_i by the same
    fraction beta of its remaining (projected) distance, smallest beta that makes the
    layout CAPT-safe (2 R_eff along the paths from there, plus margin). Returns the
    layout or None."""
    L = np.clip(((goals - x) * u).sum(1), 0, None)
    lo = np.asarray(cfg.arena_min) + np.array([cfg.R_eff, cfg.R_eff, cfg.airborne_z])
    hi = np.asarray(cfg.arena_max) - cfg.R_eff
    for margin in (cfg.spacing_margin, 0.0):
        for beta in np.arange(cfg.recovery_step, 1.0 + 1e-9, cfg.recovery_step):
            y = x + beta * L[:, None] * u
            if np.any(y < lo) or np.any(y > hi):
                continue
            yy = y.copy()
            yy[:, 2] = np.maximum(yy[:, 2], cfg.airborne_z + 1e-3)
            if capt_condition(yy, capt_assign(y, goals), cfg, margin)[0]:
                return y, beta
    return None, None


class Executor:
    """Steps the mission forward. step(dt) returns the drones' actual positions."""

    def __init__(self, cfg: DynConfig, log=print, starts=None):
        if cfg.seed is None:
            cfg = replace(cfg, seed=int(np.random.SeedSequence().entropy % 1_000_000))
        self.cfg, self._log = cfg, log
        self.seed = cfg.seed
        rng = np.random.default_rng(cfg.seed)
        self.noise_rng = np.random.default_rng(cfg.seed + 7)

        starts = sls.spawn_on_ground(cfg, rng) if starts is None else np.asarray(starts, float).copy()
        goals = sls.formation_goals(cfg)
        F = cfg.formation
        N = cfg.n_drones
        self.info = dict(seed=cfg.seed, starts=starts, goals=goals, lift_idx=[], ground_idx=list(range(N)),
                         staging=None, conflicts=[], case=None)
        self.x = starts.copy()
        self.d = np.zeros_like(starts)
        self.t, self.tau, self.leg, self.done = 0.0, 0.0, None, False
        self.queue: deque = deque()
        self.history = []
        self.events = []
        self.stats = dict(drift_replans=0, capt_violations=0, recoveries=0, scp_solves=0, scp_time=0.0)
        self.ref_now = starts.copy()
        self.min_air_sep = np.inf

        self.log("info", f"Seed {cfg.seed}. R_eff={cfg.R_eff * 100:.1f} cm, 2R_eff={cfg.d_safe * 100:.1f} cm, "
                         f"2*sqrt(2)*R_eff={cfg.d_capt * 100:.1f} cm, drift threshold "
                         f"{cfg.drift_threshold * 100:.1f} cm; in flight CAPT needs 2R_eff along its paths")
        if cfg.drift_threshold > cfg.e_track and cfg.noise_std > 0:
            self.log("info", f"Note: drift up to {cfg.drift_threshold * 100:.1f} cm is allowed but the planners only "
                             f"budget e_track = {cfg.e_track * 100:.1f} cm for it.")
        if min_pair_dist(goals) < cfg.d_safe:
            raise ValueError(f"goal spacing {min_pair_dist(goals):.3f} m < 2*R_eff={cfg.d_safe:.3f}: "
                             f"the formation itself is unsafe.")

        all_idx = list(range(N))
        if min_pair_dist(goals) < cfg.d_capt:
            self.info["case"] = "SCP whole way (goal spacing < 2*sqrt(2)*R_eff)"
            self.queue.append(dict(kind="scp", name=f"SCP: ground -> {F}", idx=all_idx,
                                   goals=capt_assign(starts, goals), obstacles=None))
        elif sls.capt_conditions(starts, goals, cfg)[0]:
            self.info["case"] = "CAPT directly from the ground"
            self.queue.append(dict(kind="capt", name=f"CAPT: ground -> {F}", goal_set=goals, u=None, recov=0))
        else:
            edges = sls.conflict_edges(starts, cfg.d_capt)
            lift = sls.min_vertex_cover(edges, N)
            ground = [i for i in all_idx if i not in lift]
            layouts = []
            if cfg.spacing_margin > 0:
                layouts.append(sls.choose_staging_targets(cfg, starts, lift, ground, margin=cfg.spacing_margin))
            layouts.append(sls.choose_staging_targets(cfg, starts, lift, ground))
            layouts = [s for s in layouts if s is not None]
            self.info.update(conflicts=edges, lift_idx=lift, ground_idx=ground)
            if not layouts:
                self.info["case"] = "SCP whole way (no staging layout fits)"
                self.queue.append(self._scp_whole_way_spec())
            else:
                self.info["case"] = "Staged: SCP lift subset -> vertical lift rest -> CAPT"
                self.queue.extend(self._staged_specs(layouts))
        self.log("info", f"Case: {self.info['case']}" +
                 (f"; lifting first: {self.info['lift_idx']}" if self.info["lift_idx"] else ""))
        self._wave_todo = bool(cfg.wave)
        self._land_todo = bool(cfg.land)
        self._formation_logged = False

    def _wave_leg(self, spec):
        """Build the WaveLeg from the current positions (drones at their formation slots).
        Line: phase from the position along the line. Circle: phase from the arc position,
        with a whole number of waves around the ring so it joins up.
        Returns None (and logs why) if the wave can't be flown safely."""
        cfg = self.cfg
        base = capt_assign(self.x, self.info["goals"])
        c = np.asarray(cfg.line_center, float)
        if cfg.formation == "circle":
            r = sls.circle_radius(cfg)
            s = r * np.arctan2(base[:, 1] - c[1], base[:, 0] - c[0])
            circ = 2 * math.pi * r
            n_waves = max(1, round(circ / cfg.wave_wavelength)) if cfg.wave_wavelength else 1
            lam = circ / n_waves
            shape = f"{n_waves} wave{'s' if n_waves > 1 else ''} around the circle"
        else:
            d = np.asarray(cfg.line_dir, float)
            d /= np.linalg.norm(d)
            s = (base - c) @ d
            lam = cfg.wave_wavelength or len(base) * cfg.delta
            shape = "along the line"
        Z = float(base[:, 2].mean())
        A = min(cfg.wave_amplitude, Z - cfg.wave_min_z, cfg.arena_max[2] - cfg.R_phys - Z)
        flat = cfg.formation == "circle" and bool(cfg.wave_revolutions) and cfg.wave_amplitude <= 0
        if flat:
            A = 0.0
            shape = "flat circle (no vertical wave)"
        elif A < 0.01:
            self.log("error", f"No room for the sine wave at Z = {Z:.2f} m (lowest point allowed "
                              f"{cfg.wave_min_z:.2f} m). Skipping it.")
            return None
        if A < cfg.wave_amplitude - 1e-9:
            self.log("info", f"Wave amplitude reduced to {A * 100:.0f} cm to stay inside the arena.")
        if flat:
            period = cfg.wave_period
        else:
            w_max = 0.85 * min(cfg.v_max / A, math.sqrt(cfg.a_max / A), (cfg.j_max / A) ** (1 / 3))
            period = max(cfg.wave_period, 2 * math.pi / w_max)
        if period > cfg.wave_period + 1e-9:
            self.log("info", f"Wave period stretched to {period:.1f} s to respect v_max / a_max / j_max.")
        T = 2 * cfg.wave_ramp + cfg.wave_cycles * period
        phi_total, center = 0.0, None
        if cfg.formation == "circle" and cfg.wave_revolutions:
            turns = round(cfg.wave_revolutions)
            T_turn = 1.875 * abs(2 * math.pi * turns) * r / (0.85 * cfg.v_max)
            if T_turn > T:
                cycles = math.ceil((T_turn - 2 * cfg.wave_ramp) / period)
                T = 2 * cfg.wave_ramp + cycles * period
                self.log("info", f"Wave lengthened to {cycles} cycles ({T:.1f} s) so {turns:+d} turn(s) of "
                                 f"the r = {r:.2f} m ring stay within v_max.")
            v_tan = 1.875 * abs(2 * math.pi * turns) * r / T
            a_tan = 5.7735 * abs(2 * math.pi * turns) * r / T**2
            if turns == 0:
                self.log("info", "wave_revolutions rounds to 0 turns; the ring does not revolve.")
            elif v_tan > 0.85 * cfg.v_max or a_tan + (1.875 * 2 * math.pi * turns / T) ** 2 * r > 0.85 * cfg.a_max:
                self.log("error", f"{turns} turn(s) in {T:.1f} s would need {v_tan:.2f} m/s round the ring "
                                  f"(v_max {cfg.v_max} m/s). Revolving skipped; the wave still runs.")
            else:
                phi_total, center = 2 * math.pi * turns, c
                shape += f", revolving {turns:+d} turn(s) (peak {v_tan:.2f} m/s)"
        leg = WaveLeg(spec["name"], spec, base, s, A, period, 2 * math.pi / lam, T,
                      cfg.wave_ramp, cfg.wave_settle, offset=self.x - base,
                      center=center, phi_total=phi_total)
        sep = min(min_pair_dist(leg.wave_ref(t)[0]) for t in np.arange(0.0, T + 1e-9, 0.05))
        if sep < cfg.d_safe:
            self.log("error", f"Sine wave would bring two drones {sep * 100:.1f} cm apart "
                              f"< 2R_eff = {cfg.d_safe * 100:.1f} cm. Skipping it.")
            return None
        self.log("info", f"Sine wave {shape}: amplitude {A * 100:.0f} cm, period {period:.1f} s, wavelength "
                         f"{lam:.2f} m, {(T - 2 * cfg.wave_ramp) / period:g} cycles + {cfg.wave_ramp:.1f} s ramps; "
                         f"closest pair on the reference {sep * 100:.1f} cm")
        return leg

    def _scp_whole_way_spec(self):
        starts, goals = self.info["starts"], self.info["goals"]
        return dict(kind="scp", name=f"SCP: ground -> {self.cfg.formation}", idx=list(range(len(starts))),
                    goals=capt_assign(starts, goals), obstacles=None)

    def _staged_specs(self, layouts):
        """P1/P2/P3 specs for the first staging layout in `layouts`; the others are
        kept on the P1 spec as fallbacks in case its SCP fails (see _p1_failed)."""
        starts, goals, cfg = self.info["starts"], self.info["goals"], self.cfg
        lift, ground = self.info["lift_idx"], self.info["ground_idx"]
        staging = layouts[0]
        self.info["staging"] = staging
        p2 = starts.copy()
        p2[:, 2] = cfg.staging_height
        p2[lift] = staging
        return [
            dict(kind="scp", name="P1 SCP: lift problem drones", idx=lift, goals=staging,
                 obstacles=starts[ground, :2] if ground else None, staging_fallbacks=layouts[1:]),
            dict(kind="straight", name="P2 vertical lift of the rest", goals=p2),
            dict(kind="capt", name=f"P3 CAPT: staging -> {cfg.formation}", goal_set=goals, u=None, recov=0),
        ]

    def _p1_failed(self, spec):
        """P1 SCP found no plan from the ground: drop the queued P2/P3 and try the next
        staging layout, or SCP the whole way. Returns the first new leg."""
        self.queue.clear()
        fallbacks = spec["staging_fallbacks"]
        if fallbacks:
            self.log("error", "P1 SCP found no plan to the staging spots with the spacing margin "
                              "-> trying the staging spots without the margin.")
            self.queue.extend(self._staged_specs(fallbacks))
        else:
            self.info["case"] = "SCP whole way (P1 SCP to the staging spots failed)"
            self.info["staging"] = None
            self.log("error", "P1 SCP found no plan to any staging layout.")
            self.log("info", f"Case: {self.info['case']}")
            self.queue.append(self._scp_whole_way_spec())
        return self._start_spec(self.queue.popleft())

    def log(self, kind, text):
        self.events.append((self.t, kind, text))
        tag = {"info": "", "replan": "REPLAN ", "error": "ERROR  ", "phase": ""}[kind]
        self._log(f"  t={self.t:6.2f}s  {tag}{text}")

    def _scp(self, name, spec, idx, goals, obstacles, v0=None, a0=None, T_hint=None, init_fn=None, h=None):
        t0 = time.perf_counter()
        p, v, a, h = sls.scp_plan(self.cfg, self.x[idx], goals, obstacles=obstacles, verbose=False,
                                  v0=v0, a0=a0, T_hint=T_hint, raw=True, label=name, init_fn=init_fn, h=h)
        self.stats["scp_solves"] += 1
        self.stats["scp_time"] += time.perf_counter() - t0
        return ScpLeg(name, spec, self.x, idx, p, v, a, h)

    def _with_pause(self, specs, V, A):
        """Optional hover before the SCP (violation_pause > 0). Without it the SCP
        starts from the drones' current velocity and acceleration, so nothing stops."""
        if self.cfg.violation_pause > 0:
            return [dict(kind="hold", name="PAUSE (CAPT broken)", T=self.cfg.violation_pause)] + specs
        if V is not None:
            specs[0] = dict(specs[0], v0=V, a0=A)
        return specs

    def _capt_broken(self, spec, goals_assigned, msg, mid_flight, V=None, A=None):
        """Error + recovery formation along the original CAPT directions (no stop)."""
        self.stats["capt_violations"] += 1
        self.log("error", f"CAPT condition broken{' mid-flight' if mid_flight else ''}: {msg}. "
                          f"Re-planning with SCP" + (" without stopping." if self.cfg.violation_pause <= 0
                                                    else f" after a {self.cfg.violation_pause:.1f} s pause."))
        all_idx = list(range(len(self.x)))
        y = None
        if spec["recov"] >= self.cfg.max_recoveries:
            self.log("info", "Too many recoveries in this leg -> SCP the rest of the way.")
        else:
            y, beta = recovery_layout(self.x, goals_assigned, spec["u"], self.cfg)
            if y is None:
                self.log("info", "No CAPT-safe layout along the CAPT directions -> SCP the rest of the way.")
        if y is None:
            new = [dict(kind="scp", name="SCP: rest of the way", idx=all_idx, goals=goals_assigned,
                        obstacles=None)]
        else:
            self.stats["recoveries"] += 1
            self.log("info", f"Recovery layout: every drone {beta * 100:.0f}% further along its CAPT "
                             f"direction. SCP there, then CAPT.")
            new = [dict(kind="scp", name="Recovery SCP: spread along CAPT directions", idx=all_idx,
                        goals=y, obstacles=None),
                   dict(spec, recov=spec["recov"] + 1)]
        for s in reversed(self._with_pause(new, V, A)):
            self.queue.appendleft(s)

    def _start_spec(self, spec):
        """Turn a spec into a leg, planned from the current actual positions (at rest)."""
        k = spec["kind"]
        if k == "hold":
            return HoldLeg(spec["name"], self.x, spec["T"])
        if k == "wave":
            return self._wave_leg(spec)
        if k == "scp":
            v0 = spec.get("v0")
            try:
                return self._scp(spec["name"], spec, spec["idx"], spec["goals"], spec["obstacles"],
                                 v0=None if v0 is None else v0[spec["idx"]],
                                 a0=None if v0 is None else spec["a0"][spec["idx"]],
                                 h=self.cfg.scp_replan_h if v0 is not None else None)
            except sls.SCPFailure:
                if v0 is None and "staging_fallbacks" in spec:
                    return self._p1_failed(spec)
                if v0 is None:
                    raise
                self.log("error", "SCP from the current velocity failed -> brief hover, then SCP from rest.")
                self.queue.appendleft({k_: v_ for k_, v_ in spec.items() if k_ not in ("v0", "a0")})
                return HoldLeg("BRAKE (SCP failed)", self.x, self.cfg.brake_time)
        if k == "straight":
            ok, msg = capt_condition(self.x, spec["goals"], self.cfg)
            if not ok:
                self.stats["capt_violations"] += 1
                self.log("error", f"Condition broken before '{spec['name']}': {msg}. SCP instead.")
                for s in reversed(self._with_pause(
                        [dict(kind="scp", name=spec["name"] + " (SCP)", idx=list(range(len(self.x))),
                              goals=spec["goals"], obstacles=None)], None, None)):
                    self.queue.appendleft(s)
                return None
            return BetaLeg(spec["name"], spec, self.x, spec["goals"], self.cfg)
        if k == "capt":
            g = capt_assign(self.x, spec["goal_set"])
            if spec["u"] is None:
                D = g - self.x
                spec["u"] = D / np.maximum(np.linalg.norm(D, axis=1, keepdims=True), 1e-9)
            ok, msg = capt_condition(self.x, g, self.cfg)
            if not ok:
                self._capt_broken(spec, g, msg, mid_flight=False)
                return None
            return BetaLeg(spec["name"], spec, self.x, g, self.cfg)
        raise ValueError(k)

    def _after_formation(self):
        """Queue the next optional stage once the formation legs are done: the wave, then
        the landing. Returns False when there is nothing left."""
        F = self.cfg.formation
        if (self._wave_todo or self._land_todo) and not self._formation_logged:
            self._formation_logged = True
            self.log("info", f"{F.capitalize()} formation reached.")
        if self._wave_todo:
            self._wave_todo = False
            self.queue.append(dict(kind="wave", name="WAVE: sine wave " +
                                   ("around the circle" if F == "circle" else "along the line")))
            return True
        if self._land_todo:
            self._land_todo = False
            self.queue.append(self._land_spec())
            return True
        return False

    def _land_spec(self):
        """Straight down to the ground below each formation slot, with the take-off's case rule:
        CAPT if the ground spots are >= 2 sqrt(2) R_eff apart, otherwise SCP."""
        cfg = self.cfg
        spots = self.info["goals"].copy()
        spots[:, 2] = 0.0
        self.info["land_spots"] = spots
        gap = min_pair_dist(spots)
        if gap >= cfg.d_capt - 1e-9:
            self.log("info", f"Landing: straight down with CAPT (ground spots {gap * 100:.1f} cm apart "
                             f">= 2*sqrt(2)*R_eff = {cfg.d_capt * 100:.1f} cm).")
            return dict(kind="capt", name="LAND CAPT: straight down to the ground", goal_set=spots,
                        u=None, recov=0)
        self.log("info", f"Landing: SCP (ground spots only {gap * 100:.1f} cm apart "
                         f"< 2*sqrt(2)*R_eff = {cfg.d_capt * 100:.1f} cm).")
        return dict(kind="scp", name="LAND SCP: down to the ground", idx=list(range(len(spots))),
                    goals=capt_assign(self.x, spots), obstacles=None, landing=True)

    def _next_leg(self):
        while True:
            if not self.queue and not self._after_formation():
                return False
            spec = self.queue.popleft()
            leg = self._start_spec(spec)
            if leg is None:
                continue
            self.leg, self.tau = leg, 0.0
            self.d[:] = 0.0
            self.history.append([self.t, self.t + leg.T, leg.name])
            self.log("phase", f">> {leg.name}  ({leg.T:.1f} s)")
            return True

    def _replan(self, worst_i, worst_d):
        leg, cfg = self.leg, self.cfg
        self.stats["drift_replans"] += 1
        _, V, A = leg.ref(self.tau)
        spec = leg.spec
        self.history[-1][1] = self.t
        T_left = max(leg.T - self.tau, 0.3)
        what = ("wave" if isinstance(leg, WaveLeg) else "SCP" if isinstance(leg, ScpLeg)
                else "CAPT" if spec["kind"] == "capt" else "straight lift")
        self.log("replan", f"drone {worst_i} drifted {worst_d * 100:.1f} cm > {cfg.drift_threshold * 100:.1f} cm "
                           f"-> re-planning {what} from the actual positions")

        if isinstance(leg, WaveLeg):
            tw = leg.t0 + self.tau
            new = WaveLeg(leg.name, spec, leg.base, leg.s, leg.A, 2 * math.pi / leg.w, leg.k, leg.T_wave,
                          leg.ramp, min(cfg.wave_settle, max(leg.T_wave - tw, 0.05)), t0=tw,
                          offset=self.x - leg.wave_ref(tw)[0],
                          center=leg.center, phi_total=leg.phi_total)
        elif isinstance(leg, ScpLeg):
            idx = list(leg.idx)
            tau0, T_old = self.tau, leg.T

            def old_rest(sgrid):
                return np.stack([leg.ref(tau0 + s * (T_old - tau0))[0][idx] for s in sgrid], axis=1)
            if spec.get("landing"):
                V, A = V.copy(), A.copy()
                v_ok = np.sqrt(2 * cfg.a_max * np.maximum(self.x[:, 2], 0.0)) * 0.9
                fast = V[:, 2] < -v_ok
                V[fast, 2] = -v_ok[fast]
                A[fast, 2] = 0.0
            try:
                new = self._scp(leg.name, spec, idx, spec["goals"], spec["obstacles"],
                                v0=V[idx], a0=A[idx], T_hint=T_left, init_fn=old_rest,
                                h=cfg.scp_replan_h)
            except sls.SCPFailure:
                self.log("error", "SCP re-plan in flight failed -> brief hover, then SCP from rest.")
                self.queue.appendleft(spec)
                new = HoldLeg("BRAKE (SCP failed)", self.x, cfg.brake_time)
        else:
            b, db, ddb = leg.beta(self.tau), leg.beta(self.tau, 1), leg.beta(self.tau, 2)
            rem = 1.0 - b
            if spec["kind"] == "capt":
                g = capt_assign(self.x, spec["goal_set"])
                same = np.allclose(g, leg.g)
            else:
                g, same = spec["goals"], True
            ok, msg = capt_condition(self.x, g, cfg)
            if ok:
                v0, a0 = (db / rem, ddb / rem) if (same and rem > 0.02) else (0.0, 0.0)
                new = BetaLeg(leg.name, spec, self.x, g, cfg, v0=v0, a0=a0, T_target=T_left)
            elif spec["kind"] == "capt":
                self._capt_broken(spec, g, msg, mid_flight=True, V=V, A=A)
                self.leg = None
                self._next_leg()
                return
            else:
                self.stats["capt_violations"] += 1
                self.log("error", f"Condition broken during '{spec['name']}': {msg}. SCP instead, no stop.")
                for s in reversed(self._with_pause(
                        [dict(kind="scp", name=spec["name"] + " (SCP)", idx=list(range(len(self.x))),
                              goals=spec["goals"], obstacles=None)], V, A)):
                    self.queue.appendleft(s)
                self.leg = None
                self._next_leg()
                return
        self.leg, self.tau = new, 0.0
        self.d[:] = 0.0
        self.history.append([self.t, self.t + new.T, new.name])

    def step(self, dt=None):
        if self.done:
            return self.x
        dt = self.cfg.dt if dt is None else dt
        if self.leg is None and not self._next_leg():
            self.done = True
            self.log("info", "Mission complete.")
            return self.x
        self.t += dt
        self.tau += dt
        P, _, _ = self.leg.ref(self.tau)
        self.ref_now = P
        cfg = self.cfg
        if not self.leg.frozen and cfg.noise_std > 0:
            air = P[:, 2] > cfg.airborne_z
            sw = cfg.noise_std * math.sqrt(2.0 / cfg.noise_tau)
            dd = -self.d / cfg.noise_tau * dt + sw * math.sqrt(dt) * self.noise_rng.standard_normal(self.d.shape)
            self.d[air] += dd[air]
            self.d[~air] = 0.0
        self.x = P + self.d
        self.x[:, 2] = np.maximum(self.x[:, 2], 0.0)
        up = self.x[:, 2] > 0.05
        if up.any():
            D = sls.pair_dists(self.x)
            iu = np.triu_indices(len(self.x), 1)
            m = (up[iu[0]] | up[iu[1]])
            if m.any():
                self.min_air_sep = min(self.min_air_sep, D[iu][m].min())
        if not self.leg.frozen:
            dn = np.linalg.norm(self.d, axis=1)
            i = int(dn.argmax())
            if dn[i] > cfg.drift_threshold:
                self._replan(i, dn[i])
                return self.x
        if self.tau >= self.leg.T - 1e-9:
            self.history[-1][1] = self.t
            self.leg = None
        return self.x

    def phases(self):
        return [(a, b, n) for a, b, n in self.history]


def run_offline(cfg: DynConfig, log=print):
    ex = Executor(cfg, log=log)
    X, R = [ex.x.copy()], [ex.x.copy()]
    while not ex.done and ex.t < cfg.t_max:
        X.append(ex.step().copy())
        R.append(ex.ref_now.copy())
    if not ex.done:
        ex.log("error", f"Stopped at t_max = {cfg.t_max} s")
    return ex, np.array(X), np.array(R)


def plot_dynamic(ex: Executor, X, R, fname):
    import matplotlib.pyplot as plt
    cfg = ex.cfg
    t = np.arange(len(X)) * cfg.dt
    sep = sls.separation_series(X, airborne_z=0.05)
    drift = np.linalg.norm(X - R, axis=2).max(axis=1)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True)
    a1.plot(t, sep * 100, label="actual closest pair (≥1 airborne)")
    a1.axhline(cfg.d_capt * 100, color="green", ls=":", label="2√2·R_eff (CAPT)")
    a1.axhline(cfg.d_safe * 100, color="orange", ls="--", label="2·R_eff")
    a1.axhline(2 * cfg.R_phys * 100, color="red", ls="--", label="2·R_phys (contact)")
    a2.plot(t, drift * 100, color="tab:purple", label="largest drift from reference")
    a2.axhline(cfg.drift_threshold * 100, color="k", ls="--", label="re-plan threshold")
    for et, kind, _ in ex.events:
        if kind == "replan":
            for a in (a1, a2):
                a.axvline(et, color="grey", lw=0.6, alpha=0.6)
        elif kind == "error":
            for a in (a1, a2):
                a.axvline(et, color="red", lw=1.2)
    for a, b, n in ex.phases():
        if n.startswith("PAUSE"):
            for ax in (a1, a2):
                ax.axvspan(a, b, color="red", alpha=0.1)
    a1.set_ylabel("cm")
    a1.set_ylim(bottom=0)
    a1.legend(fontsize=8, loc="lower right")
    a1.set_title("Separation (grey lines: drift re-plans, red: CAPT violations, shaded: pauses)", fontsize=10)
    a2.set_ylabel("cm")
    a2.set_xlabel("time [s]")
    a2.legend(fontsize=8, loc="upper right")
    for a in (a1, a2):
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(fname, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int); ap.add_argument("--seed", type=int)
    ap.add_argument("--delta", type=float); ap.add_argument("--Z", type=float)
    ap.add_argument("--spawn", type=float)
    ap.add_argument("--formation", choices=["line", "circle"], help="final formation (default line)")
    ap.add_argument("--radius", type=float, help="circle radius [m] (default: neighbours delta apart)")
    ap.add_argument("--noise", type=float, help="drift std per axis [m] (0 = off)")
    ap.add_argument("--tau", type=float, help="drift correlation time [s]")
    ap.add_argument("--thr", type=float, help="re-plan threshold [m]")
    ap.add_argument("--wave", action="store_true", help="sine wave once the formation is reached")
    ap.add_argument("--land", action="store_true", help="land straight down at the end (after the wave)")
    ap.add_argument("--no-gif", action="store_true")
    ap.add_argument("--show", action="store_true")
    args = ap.parse_args()

    cfg = DynConfig()
    for k, f in [("n", "n_drones"), ("seed", "seed"), ("delta", "delta"), ("spawn", "spawn_half_size"),
                 ("noise", "noise_std"), ("tau", "noise_tau"), ("thr", "drift_threshold"), ("formation", "formation"), ("radius", "circle_radius")]:
        if getattr(args, k) is not None:
            cfg = replace(cfg, **{f: getattr(args, k)})
    if args.Z is not None:
        cfg = replace(cfg, line_center=(cfg.line_center[0], cfg.line_center[1], args.Z))
    if args.wave:
        cfg = replace(cfg, wave=True)
    if args.land:
        cfg = replace(cfg, land=True)
    if cfg.noise_std <= 0:
        cfg = replace(cfg, noise_std=0.0, spacing_margin=0.0)

    t0 = time.perf_counter()
    ex, X, R = run_offline(cfg)
    wall = time.perf_counter() - t0
    c = ex.cfg
    sep = sls.separation_series(X, airborne_z=0.05)
    err = sls.cdist(X[-1], ex.info["goals"]).min(axis=0).max()
    s = ex.stats
    print("\n--- Summary ---------------------------------------------")
    print(f"  Mission time {ex.t:.1f} s (computed in {wall:.1f} s, of which SCP {s['scp_time']:.1f} s)")
    print(f"  Drift re-plans: {s['drift_replans']}   CAPT violations: {s['capt_violations']}   "
          f"recovery formations: {s['recoveries']}   SCP solves: {s['scp_solves']}")
    print(f"  Closest airborne pair: {sep.min() * 100:.1f} cm  (2R_eff {c.d_safe * 100:.1f}, "
          f"contact {2 * c.R_phys * 100:.1f}) -> {'CONTACT' if sep.min() < 2 * c.R_phys else 'no contact'}")
    print(f"  Final distance to formation slots: {err * 100:.1f} cm (drift is still on at the end)")

    pre = c.out_prefix + "_dyn"
    sls.plot_layout(c, ex.info, f"{pre}_layout.png")
    plot_dynamic(ex, X, R, f"{pre}_separation.png")
    np.savez(f"{pre}_traj.npz", t=np.arange(len(X)) * c.dt, actual=X, reference=R,
             phases=np.array([(a, b) for a, b, _ in ex.phases()]),
             phase_names=np.array([n for *_, n in ex.phases()]), seed=ex.seed)
    print(f"  Saved {pre}_layout.png, {pre}_separation.png, {pre}_traj.npz", end="")
    if not args.no_gif or args.show:
        c2 = replace(c, sample_dt=c.dt)
        sls.animate(c2, R, X, ex.phases(), ex.info, fname=None if args.no_gif else f"{pre}_anim.gif",
                    show=args.show)
        if not args.no_gif:
            print(f", {pre}_anim.gif", end="")
    print()


if __name__ == "__main__":
    main()
