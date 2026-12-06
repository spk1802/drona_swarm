#!/usr/bin/env python3
"""
Swarm take-off -> line formation, using CAPT and SCP.

Pipeline
--------
1. Spawn N drones at random, non-overlapping points on the ground (z = 0).
2. Decide which planner to use:
   a) delta < 2*sqrt(2)*R_eff  -> SCP the whole way (ground -> line).
   b) every ground pair >= 2*sqrt(2)*R_eff -> CAPT straight from the ground to the line.
   c) otherwise -> staged take-off:
        P1  SCP: lift the "problematic" drones (a minimum vertex cover of the
            conflict graph) to the staging height and move them to free spots.
            Drones still on the ground are treated as vertical cylinders, so a
            lifted drone never passes over one (it may sway / yaw / drift).
        P2  Lift every remaining drone straight up to the staging height.
            They are already >= 2*sqrt(2)*R_eff from everyone horizontally, so
            sway of up to R_eff - R_phys during the climb cannot cause contact.
        P3  CAPT from the (now CAPT-safe) staging layout to the line at height Z.
3. Verify the plan on a fine time grid, optionally add bounded "sway" to mimic
   imperfect tracking, report minimum separations and save plots + animation.

No controller: drones follow the planned positions exactly (plus optional sway).

Usage
-----
    pip install numpy scipy matplotlib cvxpy pillow
    python swarm_line_sim.py                     # defaults below
    python swarm_line_sim.py --n 10 --seed 3     # other spawn
    python swarm_line_sim.py --delta 0.3         # forces the SCP-all-the-way case
    python swarm_line_sim.py --show              # also open the live animation
"""

from __future__ import annotations

import argparse
import itertools
import math
import time
from dataclasses import dataclass, replace

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.distance import cdist

import warnings

import cvxpy as cp

warnings.filterwarnings("ignore", message=".*CPP backend.*")
warnings.filterwarnings("ignore", message=".*Solution may be inaccurate.*")


@dataclass
class Config:
    n_drones: int = 8
    seed: int | None = None

    drone_diagonal: float = 0.15
    e_track: float = 0.05
    e_loc: float = 0.03

    arena_min: tuple = (-2.5, -2.5, 0.0)
    arena_max: tuple = (2.5, 2.5, 2.5)
    spawn_half_size: float = 1.0
    spawn_min_gap: float = 0.07
    spawn_min_dist: float | None = None

    line_center: tuple = (0.0, 0.0, 1.0)
    line_dir: tuple = (1.0, 0.0, 0.0)
    formation: str = "line"
    delta: float = 0.50
    circle_radius: float | None = None
    circle_phase: float = 0.0
    staging_height: float = 0.20

    v_max: float = 0.5
    a_max: float = 1.0
    j_max: float = 5.0
    g: float = 9.81

    scp_h: float = 0.10
    scp_solver: str = "CLARABEL"
    scp_max_iters: int = 15
    scp_conv_tol: float = 1e-3
    scp_active_margin: float = 0.3
    scp_time_factor: float = 1.5
    scp_ramp_factor: float = 1.5
    scp_ramp_delay: float = 0.3
    scp_max_outer: int = 5
    fine_dt: float = 0.01

    candidate_grid_step: float = 0.05

    sway_amplitude: float | None = None
    sway_seed: int = 123

    sample_dt: float = 0.01
    anim_dt: float = 0.05
    out_prefix: str = "swarm_sim"
    save_gif: bool = True

    @property
    def R_phys(self) -> float:
        return self.drone_diagonal / 2.0

    @property
    def R_eff(self) -> float:
        return self.R_phys + self.e_track + self.e_loc

    @property
    def d_safe(self) -> float:
        """Separation the planners must keep (two safety spheres not touching)."""
        return 2.0 * self.R_eff

    @property
    def d_capt(self) -> float:
        """CAPT guarantee spacing for starts and goals."""
        return 2.0 * math.sqrt(2.0) * self.R_eff


def pair_dists(P: np.ndarray) -> np.ndarray:
    return cdist(P, P)


def min_pair_dist(P: np.ndarray) -> float:
    if len(P) < 2:
        return math.inf
    D = pair_dists(P)
    return D[np.triu_indices(len(P), 1)].min()


def quintic(s):
    """Rest-to-rest time scaling beta(s), s in [0, 1]."""
    s = np.clip(s, 0.0, 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def straight_line_duration(dist: float, cfg: Config) -> float:
    """Shortest T for a quintic straight line of length dist within the limits.
    Peak |v| = 1.875 D/T, peak |a| = 5.774 D/T^2, peak |jerk| = 60 D/T^3."""
    if dist < 1e-9:
        return 0.5
    T_v = 1.875 * dist / cfg.v_max
    T_a = math.sqrt(5.7735 * dist / cfg.a_max)
    T_j = (60.0 * dist / cfg.j_max) ** (1.0 / 3.0)
    return max(T_v, T_a, T_j, 0.5)


def straight_lines(starts, goals, T, dt):
    """CAPT-style synchronised straight lines. Returns t (nt,), P (nt, M, 3)."""
    t = np.arange(0.0, T + dt / 2, dt)
    t[-1] = T
    b = quintic(t / T)
    P = starts[None] + b[:, None, None] * (goals - starts)[None]
    return t, P


def spawn_on_ground(cfg: Config, rng: np.random.Generator) -> np.ndarray:
    min_d = cfg.spawn_min_dist if cfg.spawn_min_dist is not None else 2 * cfg.R_phys + cfg.spawn_min_gap
    s = cfg.spawn_half_size
    pts = []
    tries = 0
    while len(pts) < cfg.n_drones:
        p = rng.uniform(-s, s, 2)
        if all(np.linalg.norm(p - q) >= min_d for q in pts):
            pts.append(p)
        tries += 1
        if tries > 200_000:
            raise RuntimeError("Could not spawn drones without overlap: enlarge spawn area.")
    P = np.zeros((cfg.n_drones, 3))
    P[:, :2] = np.array(pts)
    return P


def circle_radius(cfg: Config) -> float:
    """Radius used for the circle: given, or the one whose neighbour chord is delta."""
    if cfg.circle_radius is not None:
        return cfg.circle_radius
    n = max(cfg.n_drones, 2)
    return cfg.delta / (2 * math.sin(math.pi / n))


def formation_goals(cfg: Config) -> np.ndarray:
    """Goal positions of the final formation at height Z (line_center[2]).
    line:   along line_dir, gap delta, centred on line_center
    circle: horizontal circle around line_center, neighbours delta apart (or circle_radius)"""
    c = np.asarray(cfg.line_center, float)
    if cfg.formation == "circle":
        r = circle_radius(cfg)
        ang = cfg.circle_phase + 2 * np.pi * np.arange(cfg.n_drones) / cfg.n_drones
        G = c + r * np.stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)], axis=1)
    elif cfg.formation == "line":
        d = np.asarray(cfg.line_dir, float)
        d /= np.linalg.norm(d)
        idx = np.arange(cfg.n_drones) - (cfg.n_drones - 1) / 2.0
        G = c + idx[:, None] * cfg.delta * d
    else:
        raise ValueError(f"Unknown formation '{cfg.formation}' (use 'line' or 'circle').")
    lo = np.asarray(cfg.arena_min) + cfg.R_phys
    hi = np.asarray(cfg.arena_max) - cfg.R_phys
    if np.any(G < lo) or np.any(G > hi):
        raise ValueError(f"The {cfg.formation} formation does not fit inside the arena "
                         f"(reduce the drone count or the gap).")
    return G


line_goals = formation_goals


def nearest_circle_phase(cfg: Config, starts: np.ndarray, steps: int = 720) -> float:
    """Ring rotation that lets the drones join the circle where it is closest to them: the
    phase minimising the total squared horizontal travel under the best slot assignment.
    One drone: the point of the circle straight out from the centre through the drone."""
    c = np.asarray(cfg.line_center, float)
    xy = np.asarray(starts, float)[:, :2] - c[:2]
    n = cfg.n_drones
    if n == 1:
        return float(math.atan2(xy[0, 1], xy[0, 0])) if np.hypot(*xy[0]) > 1e-6 else 0.0
    r = circle_radius(cfg)
    best, best_cost = 0.0, math.inf
    for phase in np.linspace(0.0, 2 * math.pi / n, steps, endpoint=False):
        ang = phase + 2 * np.pi * np.arange(n) / n
        slots = r * np.stack([np.cos(ang), np.sin(ang)], axis=1)
        cost = cdist(xy, slots, "sqeuclidean")
        row, col = linear_sum_assignment(cost)
        total = cost[row, col].sum()
        if total < best_cost:
            best, best_cost = float(phase), total
    return best


def capt_assign(starts: np.ndarray, goals: np.ndarray) -> np.ndarray:
    """Hungarian on squared distance. Returns goals reordered so goal[i] belongs to drone i."""
    _, col = linear_sum_assignment(cdist(starts, goals, "sqeuclidean"))
    return goals[col]


def capt_conditions(starts, goals, cfg: Config):
    s_min = min_pair_dist(starts)
    g_min = min_pair_dist(goals)
    return s_min >= cfg.d_capt - 1e-9 and g_min >= cfg.d_capt - 1e-9, s_min, g_min


def capt_plan(starts, goals, cfg: Config):
    goals_a = capt_assign(starts, goals)
    D = np.linalg.norm(goals_a - starts, axis=1).max()
    T = straight_line_duration(D, cfg)
    t, P = straight_lines(starts, goals_a, T, cfg.sample_dt)
    return t, P, goals_a


def conflict_edges(P: np.ndarray, thresh: float):
    D = pair_dists(P[:, :2])
    n = len(P)
    return [(i, j) for i in range(n) for j in range(i + 1, n) if D[i, j] < thresh - 1e-9]


def min_vertex_cover(edges, n, exact_limit=18):
    """Smallest set of drones whose removal leaves no conflict.
    Exact search for small swarms, greedy (max-degree) otherwise.
    Ties broken by highest total conflict degree."""
    if not edges:
        return []
    deg = np.zeros(n, int)
    for i, j in edges:
        deg[i] += 1
        deg[j] += 1
    involved = sorted({i for e in edges for i in e})

    if len(involved) <= exact_limit:
        for k in range(1, len(involved) + 1):
            best, best_score = None, -1
            for S in itertools.combinations(involved, k):
                Ss = set(S)
                if all(i in Ss or j in Ss for i, j in edges):
                    score = deg[list(S)].sum()
                    if score > best_score:
                        best, best_score = list(S), score
            if best is not None:
                return sorted(best)

    rem = list(edges)
    cover = []
    while rem:
        d = np.zeros(n, int)
        for i, j in rem:
            d[i] += 1
            d[j] += 1
        v = int(d.argmax())
        cover.append(v)
        rem = [e for e in rem if v not in e]
    return sorted(cover)


def choose_staging_targets(cfg: Config, starts, lift_idx, ground_idx, margin: float = 0.0):
    """Free spots at staging height, >= d_capt (horizontally) from every grounded
    drone and from each other. Greedy nearest-first, then Hungarian re-assignment."""
    d = cfg.d_capt + margin
    lo = np.asarray(cfg.arena_min[:2]) + cfg.R_eff
    hi = np.asarray(cfg.arena_max[:2]) - cfg.R_eff
    xs = np.arange(lo[0], hi[0] + 1e-9, cfg.candidate_grid_step)
    ys = np.arange(lo[1], hi[1] + 1e-9, cfg.candidate_grid_step)
    C = np.array(np.meshgrid(xs, ys)).reshape(2, -1).T

    if len(ground_idx):
        ok = cdist(C, starts[ground_idx, :2]).min(axis=1) >= d
        C = C[ok]

    remaining = list(lift_idx)
    chosen = []
    while remaining:
        if len(C) == 0:
            return None
        Dm = cdist(starts[remaining, :2], C)
        r, c = np.unravel_index(Dm.argmin(), Dm.shape)
        spot = C[c]
        chosen.append(spot)
        remaining.pop(r)
        C = C[np.linalg.norm(C - spot, axis=1) >= d]

    T = np.zeros((len(lift_idx), 3))
    T[:, :2] = np.array(chosen)
    T[:, 2] = cfg.staging_height
    return capt_assign(starts[lift_idx], T)


class SCPFailure(RuntimeError):
    pass


def _sample_piecewise(p, v, a, h, dt):
    """Exact positions between QP steps (constant acceleration per step).
    p: (M, K+1, 3), v: (M, K+1, 3), a: (M, K, 3)."""
    M, K1, _ = p.shape
    K = K1 - 1
    T = K * h
    t = np.arange(0.0, T + dt / 2, dt)
    t[-1] = T
    k = np.minimum((t / h).astype(int), K - 1)
    tau = t - k * h
    P = (p[:, k] + v[:, k] * tau[None, :, None] + 0.5 * a[:, k] * tau[None, :, None] ** 2)
    return t, np.transpose(P, (1, 0, 2))


def _scp_inner(cfg, starts, goals, K, h, r_pair, obstacles, r_obs, rng, verbose, v0=None, a0=None, q_init=None):
    M = len(starts)
    v0 = np.zeros((M, 3)) if v0 is None else np.clip(v0, -cfg.v_max, cfg.v_max)
    a0 = np.zeros((M, 3)) if a0 is None else np.clip(a0, -cfg.a_max, cfg.a_max)
    lo = np.asarray(cfg.arena_min) + np.array([cfg.R_phys, cfg.R_phys, 0.0])
    hi = np.asarray(cfg.arena_max) - cfg.R_phys
    gvec = np.array([0.0, 0.0, cfg.g])

    p = [cp.Variable((K + 1, 3)) for _ in range(M)]
    v = [cp.Variable((K + 1, 3)) for _ in range(M)]
    a = [cp.Variable((K, 3)) for _ in range(M)]

    base = []
    cost = 0
    for i in range(M):
        base += [
            p[i][0] == starts[i], v[i][0] == v0[i],
            p[i][K] == goals[i], v[i][K] == 0,
            cp.abs(a[i][0] - a0[i]) <= cfg.j_max * h,
            a[i][K - 1] == 0,
            p[i][1:] == p[i][:-1] + h * v[i][:-1] + (h**2 / 2) * a[i],
            v[i][1:] == v[i][:-1] + h * a[i],
            cp.abs(a[i]) <= cfg.a_max,
            cp.abs(v[i]) <= cfg.v_max,
            cp.abs(a[i][1:] - a[i][:-1]) <= cfg.j_max * h,
            p[i] >= np.tile(lo, (K + 1, 1)), p[i] <= np.tile(hi, (K + 1, 1)),
        ]
        cost += cp.sum_squares(a[i] + np.tile(gvec, (K, 1)))

    def solve(walls):
        prob = cp.Problem(cp.Minimize(cost), base + walls)
        try:
            if cfg.scp_solver == "OSQP":
                prob.solve(solver=cp.OSQP, warm_start=True, max_iter=40000,
                           eps_abs=1e-6, eps_rel=1e-6, verbose=False)
            else:
                prob.solve(solver=getattr(cp, cfg.scp_solver), verbose=False)
        except cp.SolverError:
            return None, None
        if prob.status not in ("optimal", "optimal_inaccurate"):
            return None, None
        q = np.stack([x.value for x in p])
        return q, prob.value

    if q_init is not None:
        q, f_prev = q_init, np.inf
    else:
        q, f_prev = solve([])
        if q is None:
            return None
        q = q + rng.normal(0, 1e-4, q.shape)

    for it in range(cfg.scp_max_iters):
        walls = []
        ks = np.arange(1, K)
        for i in range(M):
            for j in range(i + 1, M):
                dv = q[i, ks] - q[j, ks]
                dist = np.linalg.norm(dv, axis=1)
                act = dist < r_pair[ks, i, j] + cfg.scp_active_margin
                if not act.any():
                    continue
                kk = ks[act]
                dv, dist = dv[act], dist[act]
                small = dist < 1e-6
                if small.any():
                    dv[small] = rng.normal(size=(small.sum(), 3))
                    dist[small] = np.linalg.norm(dv[small], axis=1)
                eta = dv / dist[:, None]
                walls.append(cp.sum(cp.multiply(eta, p[i][kk] - p[j][kk]), axis=1) >= r_pair[kk, i, j])
        if obstacles is not None and len(obstacles):
            for i in range(M):
                for o in range(len(obstacles)):
                    dv = q[i, ks, :2] - obstacles[o]
                    dist = np.linalg.norm(dv, axis=1)
                    act = dist < r_obs[ks, i, o] + cfg.scp_active_margin
                    if not act.any():
                        continue
                    kk = ks[act]
                    dv, dist = dv[act], dist[act]
                    small = dist < 1e-6
                    if small.any():
                        dv[small] = rng.normal(size=(small.sum(), 2))
                        dist[small] = np.linalg.norm(dv[small], axis=1)
                    eta = dv / dist[:, None]
                    walls.append(cp.sum(cp.multiply(eta, p[i][kk, :2] - np.tile(obstacles[o], (len(kk), 1))), axis=1)
                                 >= r_obs[kk, i, o])

        q_new, f = solve(walls)
        if q_new is None:
            if verbose:
                print(f"      SCP round {it + 1}: QP infeasible")
            return None
        viol = _snapshot_violation(q_new, r_pair, obstacles, r_obs)
        move = np.abs(q_new - q).max()
        if verbose:
            print(f"      SCP round {it + 1}: cost={f:.3f}  max path change={move * 1000:.1f} mm  "
                  f"worst violation={viol * 100:.2f} cm")
        q, f_prev = q_new, f
        if viol <= 1e-4 and move < cfg.scp_conv_tol:
            break
    else:
        if _snapshot_violation(q, r_pair, obstacles, r_obs) > 1e-4:
            return None

    return np.stack([x.value for x in p]), np.stack([x.value for x in v]), np.stack([x.value for x in a])


def _snapshot_violation(q, r_pair, obstacles, r_obs):
    """Largest shortfall below the required separation over all snapshots."""
    M = q.shape[0]
    worst = 0.0
    for i in range(M):
        for j in range(i + 1, M):
            d = np.linalg.norm(q[i] - q[j], axis=1)
            worst = max(worst, (r_pair[:, i, j] - d).max())
    if obstacles is not None:
        for i in range(M):
            for o in range(len(obstacles)):
                d = np.linalg.norm(q[i, :, :2] - obstacles[o], axis=1)
                worst = max(worst, (r_obs[:, i, o] - d).max())
    return worst


def _fine_violation(P, r_pair, obstacles, r_obs):
    """Same check on the finely sampled trajectory P (nt, M, 3)."""
    return _snapshot_violation(np.transpose(P, (1, 0, 2)), r_pair, obstacles, r_obs)


def _required_sep(cfg, D_start, D_goal, t, t_ramp, t_delay):
    """Required separation over time, shape (len(t),) + D_start.shape.

    Normal pairs: d_safe = 2 R_eff the whole time.
    Pairs that start closer than d_safe (e.g. drones spawned close together on the
    ground): the requirement starts at their spawn distance and ramps up smoothly
    to d_safe over t_ramp, so they are pushed apart early instead of being allowed
    to stay that close while airborne (where sway could make them touch)."""
    base = np.minimum(cfg.d_safe, D_goal - 1e-4)
    d0 = np.minimum(D_start - 1e-4, base)
    s = quintic((np.asarray(t) - t_delay) / t_ramp)
    return d0[None] + (base - d0)[None] * s.reshape((-1,) + (1,) * D_start.ndim)


def scp_plan(cfg: Config, starts, goals, obstacles=None, label="", verbose=True,
             v0=None, a0=None, T_hint=None, raw=False, init_fn=None, h=None):
    """Collision-free rest-to-rest trajectories for the M drones in `starts`.

    Drone-drone separation uses the full 3-D distance. `obstacles` are static
    (x, y) points (drones still on the ground) treated as vertical cylinders, so a
    flying drone keeps the horizontal clearance and never passes over them.
    v0, a0: initial velocity / acceleration (re-planning in flight); default at rest.
    T_hint: preferred duration (e.g. the time left in the plan being replaced).
    raw=True returns (p, v, a, h) per QP step instead of a sampled trajectory.
    init_fn(s) -> (M, len(s), 3): first guess along normalised time s in [0, 1]
    (e.g. the remainder of the plan being replaced)."""
    rng = np.random.default_rng(cfg.seed + 999)
    M = len(starts)
    D0, DG = pair_dists(starts), pair_dists(goals)
    np.fill_diagonal(D0, np.inf)
    np.fill_diagonal(DG, np.inf)
    ramp_delay = cfg.scp_ramp_delay
    D0_req = D0.copy()
    if v0 is not None:
        v0a = np.asarray(v0, float)
        dp = starts[:, None] - starts[None]
        dv = v0a[:, None] - v0a[None]
        closing = np.clip(-(dp * dv).sum(-1) / np.maximum(np.linalg.norm(dp, axis=-1), 1e-9), 0, None)
        np.fill_diagonal(closing, 0.0)
        floor = np.minimum(D0, 2 * cfg.R_phys + 0.01)
        D0_req = np.maximum(floor, D0 - closing**2 / (2 * cfg.a_max) - 0.005)
        np.fill_diagonal(D0_req, np.inf)
        ramp_delay = max(ramp_delay, closing.max() / cfg.a_max)
    gaps = [np.clip(cfg.d_safe - D0[np.isfinite(D0)], 0, None).max(initial=0) / 2]
    if obstacles is not None and len(obstacles):
        O0 = cdist(starts[:, :2], obstacles)
        OG = cdist(goals[:, :2], obstacles)
        if v0 is not None:
            dp = starts[:, None, :2] - obstacles[None]
            cl = np.clip(-(dp * np.asarray(v0, float)[:, None, :2]).sum(-1)
                         / np.maximum(np.linalg.norm(dp, axis=-1), 1e-9), 0, None)
            O0 = np.maximum(np.minimum(O0, 2 * cfg.R_phys + 0.01), O0 - cl**2 / (2 * cfg.a_max) - 0.005)
            ramp_delay = max(ramp_delay, cl.max(initial=0) / cfg.a_max)
        gaps.append(np.clip(cfg.d_safe - O0, 0, None).max(initial=0))
    else:
        obstacles = None
    t_ramp = cfg.scp_ramp_factor * straight_line_duration(max(max(gaps), 1e-3), cfg)

    D = np.linalg.norm(goals - starts, axis=1).max()
    T = max(1.0, cfg.scp_time_factor * straight_line_duration(D, cfg), 1.5 * t_ramp + cfg.scp_ramp_delay)
    if T_hint is not None:
        T = max(T_hint, 0.5)
    h = cfg.scp_h if h is None else h

    for outer in range(cfg.scp_max_outer):
        K = max(4, int(math.ceil(T / h)))
        h_eff = T / K
        tk = np.arange(K + 1) * h_eff
        r_pair = _required_sep(cfg, D0_req, DG, tk, t_ramp, ramp_delay)
        r_obs = _required_sep(cfg, O0, OG, tk, t_ramp, ramp_delay) if obstacles is not None else None
        if verbose:
            print(f"    [{label}] SCP attempt {outer + 1}: M={M}, T={T:.2f}s, h={h_eff:.3f}s, K={K}, "
                  f"separation ramp {t_ramp:.2f}s")
        t0 = time.perf_counter()
        q_init = None
        if init_fn is not None:
            sgrid = tk / T
            q_init = init_fn(sgrid)
            q_init = (q_init + (starts - q_init[:, 0])[:, None] * (1 - sgrid)[None, :, None]
                      + (goals - q_init[:, -1])[:, None] * sgrid[None, :, None])
        res = _scp_inner(cfg, starts, goals, K, h_eff, r_pair, obstacles, r_obs, rng, verbose, v0, a0, q_init)
        if verbose:
            print(f"      solve time {time.perf_counter() - t0:.2f}s")
        if res is None:
            T *= 1.5
            continue
        p, v, a = res
        t, P = _sample_piecewise(p, v, a, h_eff, cfg.sample_dt)
        rf_pair = _required_sep(cfg, D0_req, DG, t, t_ramp, ramp_delay)
        rf_obs = _required_sep(cfg, O0, OG, t, t_ramp, ramp_delay) if obstacles is not None else None
        fine = _fine_violation(P, rf_pair, obstacles, rf_obs)
        if fine > 2e-3:
            if verbose:
                print(f"      fine check failed (shortfall {fine * 100:.1f} cm) -> halving h")
            h /= 2
            continue
        if raw:
            return p, v, a, h_eff
        return t, P
    raise SCPFailure(f"SCP could not find a safe plan for '{label}'.")


class Timeline:
    def __init__(self, P0: np.ndarray, dt: float):
        self.dt = dt
        self.frames = [P0.copy()]
        self.phases = []

    @property
    def t_now(self):
        return (len(self.frames) - 1) * self.dt

    def add_phase(self, name, moving_idx, P_moving):
        """P_moving: (nt, M, 3) sampled at self.dt; other drones hold position."""
        t0 = self.t_now
        last = self.frames[-1]
        for k in range(1, len(P_moving)):
            F = last.copy()
            F[moving_idx] = P_moving[k]
            self.frames.append(F)
        self.phases.append((t0, self.t_now, name))

    def array(self):
        return np.stack(self.frames)


def add_sway(P: np.ndarray, cfg: Config):
    A = cfg.e_track if cfg.sway_amplitude is None else cfg.sway_amplitude
    if A <= 0:
        return P.copy()
    rng = np.random.default_rng(cfg.sway_seed)
    nt, N, _ = P.shape
    t = np.arange(nt) * cfg.sample_dt
    S = np.zeros_like(P)
    for i in range(N):
        for ax in range(3):
            for _ in range(3):
                f = rng.uniform(0.2, 1.5)
                S[:, i, ax] += rng.uniform(0.3, 1.0) * np.sin(2 * np.pi * f * t + rng.uniform(0, 2 * np.pi))
        S[:, i] *= A / np.linalg.norm(S[:, i], axis=1).max()
    w = np.clip(P[:, :, 2] / 0.05, 0.0, 1.0)[:, :, None]
    Q = P + w * S
    Q[:, :, 2] = np.maximum(Q[:, :, 2], 0.0)
    return Q


def separation_series(P: np.ndarray, airborne_z: float | None = None):
    """Closest pair at every sample. With airborne_z, only pairs where at least one
    drone is above airborne_z count (ground-to-ground spawn spacing is ignored)."""
    nt, N, _ = P.shape
    iu = np.triu_indices(N, 1)
    out = np.full(nt, np.inf)
    for k in range(nt):
        d = pair_dists(P[k])[iu]
        if airborne_z is not None:
            up = P[k, :, 2] > airborne_z
            d = d[up[iu[0]] | up[iu[1]]]
        if d.size:
            out[k] = d.min()
    return out


def plan_mission(cfg: Config, verbose=True):
    if cfg.seed is None:
        cfg = replace(cfg, seed=int(np.random.SeedSequence().entropy % 1_000_000))
    print(f"Seed {cfg.seed}  (re-run this exact layout with --seed {cfg.seed})")
    rng = np.random.default_rng(cfg.seed)
    starts = spawn_on_ground(cfg, rng)
    goals = formation_goals(cfg)

    info = dict(seed=cfg.seed, starts=starts, goals=goals, lift_idx=[], ground_idx=list(range(cfg.n_drones)),
                staging=None, conflicts=[], case=None)

    print(f"R_phys={cfg.R_phys:.3f} m  R_eff={cfg.R_eff:.3f} m  "
          f"2R_eff={cfg.d_safe:.3f} m  2*sqrt(2)*R_eff={cfg.d_capt:.3f} m")
    print(f"Spawned {cfg.n_drones} drones; min ground spacing {min_pair_dist(starts):.3f} m; "
          f"{cfg.formation}, closest goal spacing = {min_pair_dist(goals):.3f} m at Z = {cfg.line_center[2]:.2f} m")

    if min_pair_dist(goals) < cfg.d_safe:
        raise ValueError(f"goal spacing {min_pair_dist(goals):.3f} m < 2*R_eff={cfg.d_safe:.3f}: "
                         f"the formation itself is unsafe.")

    tl = Timeline(starts, cfg.sample_dt)
    all_idx = np.arange(cfg.n_drones)

    def scp_whole_way(reason):
        info["case"] = f"SCP whole way ({reason})"
        print(f"\nCASE: {info['case']}")
        goals_a = capt_assign(starts, goals)
        _, P = scp_plan(cfg, starts, goals_a, label="ground->line", verbose=verbose)
        tl.add_phase(f"SCP: ground -> {cfg.formation}", all_idx, P)

    if min_pair_dist(goals) < cfg.d_capt:
        scp_whole_way(f"goal spacing {min_pair_dist(goals):.3f} < 2*sqrt(2)*R_eff {cfg.d_capt:.3f}")
        return tl, info

    ok, s_min, g_min = capt_conditions(starts, goals, cfg)
    if ok:
        info["case"] = "CAPT directly from the ground"
        print(f"\nCASE: {info['case']} (start spacing {s_min:.3f}, goal spacing {g_min:.3f})")
        _, P, _ = capt_plan(starts, goals, cfg)
        tl.add_phase(f"CAPT: ground -> {cfg.formation}", all_idx, P)
        return tl, info

    edges = conflict_edges(starts, cfg.d_capt)
    lift = min_vertex_cover(edges, cfg.n_drones)
    ground = [i for i in range(cfg.n_drones) if i not in lift]
    info.update(conflicts=edges, lift_idx=lift, ground_idx=ground)
    print(f"\nCASE: staged take-off. {len(edges)} conflicting pair(s) closer than "
          f"{cfg.d_capt:.3f} m: {edges}")
    print(f"  Drones to lift first (min vertex cover): {lift}")

    staging = choose_staging_targets(cfg, starts, lift, ground)
    if staging is None:
        print("  No free staging spots found in the arena -> falling back to SCP whole way.")
        scp_whole_way("no staging layout fits")
        return tl, info
    info["staging"] = staging
    info["case"] = "Staged: SCP lift subset -> vertical lift rest -> CAPT"

    print("  P1: SCP lift + relocate of the problematic drones")
    _, P1 = scp_plan(cfg, starts[lift], staging, obstacles=starts[ground, :2],
                     label="lift subset", verbose=verbose)
    tl.add_phase("P1  SCP: lift problem drones", lift, P1)

    if ground:
        print("  P2: vertical lift of the remaining drones")
        s2 = starts[ground]
        g2 = s2.copy()
        g2[:, 2] = cfg.staging_height
        T2 = straight_line_duration(cfg.staging_height, cfg)
        _, P2 = straight_lines(s2, g2, T2, cfg.sample_dt)
        tl.add_phase("P2  vertical lift of the rest", ground, P2)

    layout = tl.frames[-1].copy()
    ok3, s3, g3 = capt_conditions(layout, goals, cfg)
    print(f"  Staging layout min spacing {s3:.3f} m (need {cfg.d_capt:.3f}) -> CAPT guarantee: {ok3}")
    _, P3, _ = capt_plan(layout, goals, cfg)
    tl.add_phase(f"P3  CAPT: staging -> {cfg.formation}", all_idx, P3)
    return tl, info


def plot_layout(cfg, info, fname):
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle

    S, G = info["starts"], info["goals"]
    fig, ax = plt.subplots(figsize=(7, 7))
    for i, j in info["conflicts"]:
        ax.plot(*S[[i, j], :2].T, "r-", lw=1.2, alpha=0.7)
    for i, p in enumerate(S):
        lifted = i in info["lift_idx"]
        ax.add_patch(Circle(p[:2], cfg.R_eff, fill=False, ls="--", color="grey", lw=0.8))
        ax.add_patch(Circle(p[:2], cfg.R_phys, color="tab:orange" if lifted else "tab:blue", alpha=0.8))
        ax.annotate(str(i), p[:2], ha="center", va="center", fontsize=8, color="white")
    if info["staging"] is not None:
        for k, i in enumerate(info["lift_idx"]):
            st = info["staging"][k]
            ax.annotate("", st[:2], S[i, :2], arrowprops=dict(arrowstyle="->", color="tab:orange"))
            ax.add_patch(Circle(st[:2], cfg.R_phys, fill=False, color="tab:orange", lw=1.5))
    ax.plot(G[:, 0], G[:, 1], "g^", ms=8, label=f"line goals (Z={cfg.line_center[2]})")
    ax.plot([], [], "r-", label=f"conflict (< {cfg.d_capt:.2f} m)")
    ax.plot([], [], "o", color="tab:orange", label="lifted first")
    ax.plot([], [], "o", color="tab:blue", label="lifted later / CAPT")
    ax.set_xlim(cfg.arena_min[0], cfg.arena_max[0])
    ax.set_ylim(cfg.arena_min[1], cfg.arena_max[1])
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_title(f"Top view: spawn, conflicts and staging\n{info['case']}", fontsize=10)
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(fname, dpi=130)
    plt.close(fig)


def plot_separation(cfg, t, sep_plan, sep_sway, phases, fname):
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(9, 4))
    ax.plot(t, sep_plan * 100, label="planned")
    if sep_sway is not None:
        ax.plot(t, sep_sway * 100, label="with sway", alpha=0.8)
    ax.axhline(cfg.d_safe * 100, color="orange", ls="--", label="2·R_eff")
    ax.axhline(2 * cfg.R_phys * 100, color="red", ls="--", label="2·R_phys (contact)")
    y_top = ax.get_ylim()[1]
    for n_ph, (a, b, name) in enumerate(phases):
        ax.axvline(a, color="k", lw=0.5)
        ax.text(a + 0.05, y_top * (0.97 - 0.06 * (n_ph % 3)), name.split(":")[0], fontsize=8, va="top")
    ax.set_xlabel("time [s]")
    ax.set_ylabel("closest pair [cm]")
    ax.set_title("Minimum pairwise distance (3-D)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="lower right")
    fig.tight_layout()
    fig.savefig(fname, dpi=130)
    plt.close(fig)


def _phase_at(phases, tt):
    for a, b, name in phases:
        if a - 1e-9 <= tt <= b + 1e-9:
            return name
    return ""


def animate(cfg, P_plan, P_show, phases, info, fname=None, show=False):
    """3-D animation. Falls back to a 2-D top + side view when the matplotlib
    install has no working 3-D projection (common with apt + pip matplotlib mixed)."""
    import matplotlib.pyplot as plt
    from matplotlib import animation

    step = max(1, int(round(cfg.anim_dt / cfg.sample_dt)))
    idx = np.arange(0, len(P_show), step)
    if idx[-1] != len(P_show) - 1:
        idx = np.append(idx, len(P_show) - 1)
    N = P_show.shape[1]
    colors = ["tab:orange" if i in info["lift_idx"] else "tab:blue" for i in range(N)]
    G = info["goals"]
    lo, hi = np.array(cfg.arena_min), np.array(cfg.arena_max)
    z_top = max(1.5, cfg.line_center[2] + 0.5)

    try:
        fig = plt.figure(figsize=(8, 6.5))
        ax = fig.add_subplot(111, projection="3d")
        use_3d = True
    except (ValueError, KeyError, ImportError):
        plt.close("all")
        use_3d = False
        print("\n  [animate] 3-D projection unavailable in this matplotlib install -> 2-D top/side view.")

    if use_3d:
        ax.scatter(*G.T, marker="^", color="green", s=30, alpha=0.5)
        for i in range(N):
            ax.plot(*P_plan[:, i].T, color=colors[i], lw=0.6, alpha=0.3)
        scat = ax.scatter(*P_show[0].T, c=colors, s=40, depthshade=False)
        ax.set_xlim(lo[0], hi[0]); ax.set_ylim(lo[1], hi[1]); ax.set_zlim(0, z_top)
        ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
        title = ax.set_title("")

        def update(f):
            k = idx[f]
            Pk = P_show[k]
            scat._offsets3d = (Pk[:, 0], Pk[:, 1], Pk[:, 2])
            tt = k * cfg.sample_dt
            title.set_text(f"t = {tt:5.2f} s   {_phase_at(phases, tt)}\n"
                           f"min sep {min_pair_dist(Pk) * 100:5.1f} cm")
            return scat, title
    else:
        fig, (ax_t, ax_s) = plt.subplots(1, 2, figsize=(12, 5.5))
        views = [(ax_t, (0, 1), "top view (x-y)", (lo[1], hi[1]), "y"),
                 (ax_s, (0, 2), "side view (x-z)", (0, z_top), "z")]
        scats = []
        for a_, (c0, c1), name, ylim, ylab in views:
            a_.plot(G[:, c0], G[:, c1], "g^", alpha=0.5)
            for i in range(N):
                a_.plot(P_plan[:, i, c0], P_plan[:, i, c1], color=colors[i], lw=0.6, alpha=0.3)
            scats.append(a_.scatter(P_show[0, :, c0], P_show[0, :, c1], c=colors, s=40, zorder=3))
            a_.set_xlim(lo[0], hi[0]); a_.set_ylim(*ylim)
            a_.set_xlabel("x"); a_.set_ylabel(ylab); a_.set_title(name, fontsize=9)
            a_.grid(alpha=0.3)
        ax_t.set_aspect("equal")
        title = fig.suptitle("")

        def update(f):
            k = idx[f]
            Pk = P_show[k]
            scats[0].set_offsets(Pk[:, [0, 1]])
            scats[1].set_offsets(Pk[:, [0, 2]])
            tt = k * cfg.sample_dt
            title.set_text(f"t = {tt:5.2f} s   {_phase_at(phases, tt)}   "
                           f"min sep {min_pair_dist(Pk) * 100:5.1f} cm")
            return (*scats, title)

    anim = animation.FuncAnimation(fig, update, frames=len(idx), interval=cfg.anim_dt * 1000, blit=False)
    if fname:
        anim.save(fname, writer=animation.PillowWriter(fps=int(round(1 / cfg.anim_dt))))
    if show:
        plt.show()
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--n", type=int)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--delta", type=float)
    ap.add_argument("--Z", type=float)
    ap.add_argument("--formation", choices=["line", "circle"], help="final formation (default line)")
    ap.add_argument("--radius", type=float, help="circle radius [m] (default: neighbours delta apart)")

    ap.add_argument("--spawn", type=float, help="spawn half-size [m]")
    ap.add_argument("--sway", type=float, help="sway amplitude [m], 0 disables")
    ap.add_argument("--no-gif", action="store_true")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    cfg = Config()
    if args.n is not None: cfg = replace(cfg, n_drones=args.n)
    if args.seed is not None: cfg = replace(cfg, seed=args.seed)
    if args.delta is not None: cfg = replace(cfg, delta=args.delta)
    if args.Z is not None: cfg = replace(cfg, line_center=(cfg.line_center[0], cfg.line_center[1], args.Z))
    if args.formation is not None: cfg = replace(cfg, formation=args.formation)
    if args.radius is not None: cfg = replace(cfg, circle_radius=args.radius)
    if args.spawn is not None: cfg = replace(cfg, spawn_half_size=args.spawn)
    if args.sway is not None: cfg = replace(cfg, sway_amplitude=args.sway)
    if args.no_gif: cfg = replace(cfg, save_gif=False)

    t0 = time.perf_counter()
    tl, info = plan_mission(cfg, verbose=not args.quiet)
    P = tl.array()
    t = np.arange(len(P)) * cfg.sample_dt
    print(f"\nPlanning done in {time.perf_counter() - t0:.2f}s, mission length {t[-1]:.2f}s")

    sep_plan = separation_series(P)
    Q = add_sway(P, cfg)
    sep_sway = separation_series(Q)
    air_plan = separation_series(P, airborne_z=0.05)
    air_sway = separation_series(Q, airborne_z=0.05)
    print("\n--- Verification (pairs with at least one drone above 5 cm) ---")
    for (a, b, name) in tl.phases:
        m = (t >= a) & (t <= b)
        print(f"  {name:32s} planned min {air_plan[m].min() * 100:6.1f} cm   "
              f"with sway {air_sway[m].min() * 100:6.1f} cm")
    print(f"  Closest spawn pair on the ground: {min_pair_dist(info['starts']) * 100:.1f} cm")
    print(f"  Overall planned min separation : {sep_plan.min() * 100:.1f} cm "
          f"(2R_eff = {cfg.d_safe * 100:.1f}, contact = {2 * cfg.R_phys * 100:.1f})")
    print(f"  Overall with sway (|sway|<={(cfg.e_track if cfg.sway_amplitude is None else cfg.sway_amplitude) * 100:.0f} cm): "
          f"{sep_sway.min() * 100:.1f} cm")
    print(f"  Any contact (sep < 2R_phys)?   : {'YES' if sep_sway.min() < 2 * cfg.R_phys else 'no'}")
    final = P[-1]
    err = cdist(final, info["goals"]).min(axis=0).max()
    print(f"  Final formation error           : {err * 1000:.2f} mm")

    pre = cfg.out_prefix
    plot_layout(cfg, info, f"{pre}_layout.png")
    plot_separation(cfg, t, sep_plan, sep_sway, tl.phases, f"{pre}_separation.png")
    np.savez(f"{pre}_traj.npz", t=t, planned=P, with_sway=Q,
             phases=np.array([(a, b) for a, b, _ in tl.phases]),
             phase_names=np.array([n for *_, n in tl.phases]))
    print(f"\nSaved {pre}_layout.png, {pre}_separation.png, {pre}_traj.npz", end="")
    if cfg.save_gif or args.show:
        animate(cfg, P, Q, tl.phases, info,
                fname=f"{pre}_anim.gif" if cfg.save_gif else None, show=args.show)
        if cfg.save_gif:
            print(f", {pre}_anim.gif", end="")
    print()


if __name__ == "__main__":
    main()
