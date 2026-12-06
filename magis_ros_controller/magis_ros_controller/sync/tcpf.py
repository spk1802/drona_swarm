from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Callable, Optional, Sequence

import numpy as np


@dataclass
class TCPFConfig:

    a: float = 2.0
    b: float = 2.5
    d: float = 1.2
    gamma_dot_nom: float = 1.0
    gamma_dot_min: float = 0.2
    gamma_dot_max: float = 1.25
    gamma_ddot_max: float = 2.5
    tangent_eps: float = 0.05
    alpha_max: float = 1.0
    vel_weight: float = 0.25
    max_z_speed: float = 0.18
    wrap_period: float = 0.0


@dataclass
class DroneSyncState:

    gamma: float = 0.0
    gamma_dot: float = 1.0
    gamma_ddot: float = 0.0
    alpha_bar: float = 0.0
    tau_s: float = 0.0
    active: bool = True
    held: bool = False


@dataclass
class SyncCommand:

    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    gamma: float
    gamma_dot: float
    gamma_ddot: float
    alpha_bar: float
    tau_s: float
    gamma_eval: float


def _wrap_diff(diff: float, period: float) -> float:
    if period <= 0.0:
        return diff
    return (diff + 0.5 * period) % period - 0.5 * period


def tangent_tracking_error(
    p_d: Sequence[float] | np.ndarray,
    dp_dgamma: Sequence[float] | np.ndarray,
    pos: Sequence[float] | np.ndarray,
    vel: Optional[Sequence[float] | np.ndarray] = None,
    gamma_dot: float = 1.0,
    eps: float = 0.05,
    vel_weight: float = 0.25,
    alpha_max: float = 1.0,
) -> float:
    t = np.asarray(dp_dgamma, dtype=float)
    t_norm_sq = float(np.dot(t, t))
    if t_norm_sq < 1e-12:
        return 0.0

    e_pos = np.asarray(p_d, dtype=float) - np.asarray(pos, dtype=float)
    err = e_pos
    if vel is not None and vel_weight > 0.0:
        e_vel = gamma_dot * t - np.asarray(vel, dtype=float)
        err = e_pos + vel_weight * e_vel

    raw = float(np.dot(t, err)) / (math.sqrt(t_norm_sq) + eps)
    if alpha_max > 0.0:
        return alpha_max * math.tanh(raw / alpha_max)
    return raw


def _default_adjacency(n: int) -> np.ndarray:
    if n <= 1:
        return np.zeros((n, n), dtype=float)
    adj = np.ones((n, n), dtype=float) - np.eye(n, dtype=float)
    return adj / float(n - 1)


def directed_ring_adjacency(n: int) -> np.ndarray:
    if n <= 1:
        return np.zeros((n, n), dtype=float)
    adj = np.zeros((n, n), dtype=float)
    for i in range(n):
        adj[i, (i - 1) % n] = 1.0
    return adj


def make_adjacency(n: int, topology: str = 'complete') -> np.ndarray:
    topo = str(topology).strip().lower()
    if topo == 'complete':
        return _default_adjacency(n)
    if topo == 'directed_ring':
        return directed_ring_adjacency(n)
    if topo == 'ring':
        if n <= 1:
            return np.zeros((n, n), dtype=float)
        if n == 2:
            return np.array([[0.0, 1.0], [1.0, 0.0]], dtype=float)
        adj = np.zeros((n, n), dtype=float)
        for i in range(n):
            adj[i, (i - 1) % n] = 0.5
            adj[i, (i + 1) % n] = 0.5
        return adj
    raise ValueError(f"topology must be 'complete', 'ring', or 'directed_ring' (got '{topology}')")


TrajectoryFn = Callable[[float], tuple[Sequence[float], Sequence[float], Sequence[float]]]


class TrajectorySyncEngine:

    def __init__(
        self,
        n_drones: int,
        cfg: Optional[TCPFConfig] = None,
        adjacency: Optional[np.ndarray] = None,
    ):
        if n_drones < 1:
            raise ValueError('n_drones must be >= 1')
        self.n = int(n_drones)
        self.cfg = cfg or TCPFConfig()
        if adjacency is None:
            self.adj = _default_adjacency(self.n)
        else:
            adj = np.asarray(adjacency, dtype=float)
            if adj.shape != (self.n, self.n):
                raise ValueError(f'adjacency must have shape {(self.n, self.n)}')
            self.adj = adj
        self.states = [
            DroneSyncState(gamma=0.0, gamma_dot=self.cfg.gamma_dot_nom)
            for _ in range(self.n)
        ]

    def reset(self, gamma0: float = 0.0, gamma_dot0: Optional[float] = None) -> None:
        gdot = self.cfg.gamma_dot_nom if gamma_dot0 is None else float(gamma_dot0)
        for st in self.states:
            st.gamma = float(gamma0)
            st.gamma_dot = gdot
            st.gamma_ddot = 0.0
            st.alpha_bar = 0.0
            st.tau_s = 0.0
            st.held = False

    def set_active(self, idx: int, active: bool) -> None:
        self.states[idx].active = bool(active)

    def set_held(self, idx: int, held: bool) -> None:
        self.states[idx].held = bool(held)

    def align_to(self, gamma: float, gamma_dot: Optional[float] = None) -> None:
        gdot = self.cfg.gamma_dot_nom if gamma_dot is None else float(gamma_dot)
        for st in self.states:
            if st.active:
                st.gamma = float(gamma)
                st.gamma_dot = gdot
                st.gamma_ddot = 0.0
                st.alpha_bar = 0.0

    def step(
        self,
        dt: float,
        trajectories: TrajectoryFn | Sequence[TrajectoryFn],
        positions: Sequence[Optional[Sequence[float]]],
        velocities: Optional[Sequence[Optional[Sequence[float]]]] = None,
        tau_leads: Optional[Sequence[float]] = None,
        held: bool = False,
        gamma_dot_nom: Optional[float] = None,
        adjacency: Optional[np.ndarray] = None,
    ) -> list[SyncCommand]:
        if dt <= 0.0 or not math.isfinite(dt):
            raise ValueError('dt must be finite and positive')

        traj_list: Sequence[TrajectoryFn]
        if callable(trajectories):
            traj_list = [trajectories] * self.n
        else:
            traj_list = trajectories
            if len(traj_list) != self.n:
                raise ValueError(f'expected {self.n} trajectories, got {len(traj_list)}')

        if len(positions) != self.n:
            raise ValueError(f'expected {self.n} positions, got {len(positions)}')

        if adjacency is None:
            adj = self.adj
        else:
            adj = np.asarray(adjacency, dtype=float)
            if adj.shape != (self.n, self.n):
                raise ValueError(f'adjacency must have shape {(self.n, self.n)}')

        cfg = self.cfg
        target_gdot = cfg.gamma_dot_nom if gamma_dot_nom is None else max(0.0, float(gamma_dot_nom))
        gammas_before = [st.gamma for st in self.states]
        active = [st.active for st in self.states]

        commands: list[SyncCommand] = []
        new_gammas = list(gammas_before)

        for i, st in enumerate(self.states):
            tau_i = max(0.0, float(tau_leads[i])) if tau_leads is not None else 0.0
            st.tau_s = tau_i

            if held or st.held or not st.active:
                st.gamma_dot = 0.0
                st.gamma_ddot = 0.0
                st.alpha_bar = 0.0
                p_h, _, _ = traj_list[i](st.gamma)
                commands.append(SyncCommand(
                    pos=np.asarray(p_h, dtype=float),
                    vel=np.zeros(3, dtype=float),
                    acc=np.zeros(3, dtype=float),
                    gamma=st.gamma,
                    gamma_dot=0.0,
                    gamma_ddot=0.0,
                    alpha_bar=0.0,
                    tau_s=tau_i,
                    gamma_eval=st.gamma,
                ))
                continue

            p_nom, dp_nom, _ = traj_list[i](gammas_before[i])
            dp_nom_arr = np.asarray(dp_nom, dtype=float)
            pos_i = positions[i]
            vel_i = velocities[i] if velocities is not None else None
            if pos_i is None:
                alpha_bar = 0.0
            else:
                alpha_bar = tangent_tracking_error(
                    p_nom,
                    dp_nom_arr,
                    pos_i,
                    vel_i,
                    gamma_dot=st.gamma_dot,
                    eps=cfg.tangent_eps,
                    vel_weight=cfg.vel_weight,
                    alpha_max=cfg.alpha_max,
                )

            consensus = 0.0
            row_weight = 0.0
            active_weight = 0.0
            for j in range(self.n):
                w = float(adj[i, j])
                if i == j or w <= 0.0:
                    continue
                row_weight += w
                if not active[j]:
                    continue
                active_weight += w
                diff = _wrap_diff(gammas_before[i] - gammas_before[j], cfg.wrap_period)
                consensus += w * diff
            if active_weight > 0.0 and active_weight < row_weight:
                consensus *= row_weight / active_weight

            gddot = (
                -cfg.b * (st.gamma_dot - target_gdot)
                - cfg.a * consensus
                - cfg.d * alpha_bar
            )
            gddot = max(-cfg.gamma_ddot_max, min(cfg.gamma_ddot_max, gddot))

            gdot = st.gamma_dot + gddot * dt
            eff_max = cfg.gamma_dot_max
            dz_dgamma = abs(float(dp_nom_arr[2]))
            if cfg.max_z_speed > 0.0 and dz_dgamma > 1e-6:
                eff_max = min(eff_max, cfg.max_z_speed / dz_dgamma)
            eff_min = min(cfg.gamma_dot_min, target_gdot, eff_max)
            gdot = max(eff_min, min(eff_max, gdot))

            gamma_next = gammas_before[i] + gdot * dt
            new_gammas[i] = gamma_next
            st.gamma_dot = gdot
            st.gamma_ddot = gddot
            st.alpha_bar = alpha_bar

            gamma_eval = gamma_next + tau_i
            p_lead, dp_lead, d2p_lead = traj_list[i](gamma_eval)
            p_arr = np.asarray(p_lead, dtype=float)
            dp_arr = np.asarray(dp_lead, dtype=float)
            d2p_arr = np.asarray(d2p_lead, dtype=float)

            v_ref = gdot * dp_arr
            a_ref = (gdot * gdot) * d2p_arr + gddot * dp_arr
            commands.append(SyncCommand(
                pos=p_arr,
                vel=v_ref,
                acc=a_ref,
                gamma=gamma_next,
                gamma_dot=gdot,
                gamma_ddot=gddot,
                alpha_bar=alpha_bar,
                tau_s=tau_i,
                gamma_eval=gamma_eval,
            ))

        for i, st in enumerate(self.states):
            st.gamma = new_gammas[i]

        return commands

    def summary(self) -> tuple[float, float, float, int]:
        act = [st for st in self.states if st.active]
        if not act:
            return 0.0, 0.0, 0.0, 0
        gammas = [st.gamma for st in act]
        alphas = [abs(st.alpha_bar) for st in act]
        return (
            float(sum(gammas) / len(gammas)),
            float(max(gammas) - min(gammas)),
            float(max(alphas)),
            len(act),
        )
