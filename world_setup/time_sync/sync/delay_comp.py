from __future__ import annotations

import csv
from dataclasses import dataclass
import math
from typing import Optional, Sequence

import numpy as np

from magis_ros_controller import magis_model as mm


def next_tx_slot(
    now: float,
    period: float,
    phase_s: float = 0.0,
    eps: float = 1e-6,
) -> float:
    if period <= 0.0 or not math.isfinite(period):
        raise ValueError('period must be finite and positive')
    phase = phase_s % period
    k = math.ceil((now + eps - phase) / period)
    slot = k * period + phase
    if slot <= now + eps:
        slot += period
    return slot


@dataclass
class DelayCompConfig:

    l_act_s: float = 0.04
    beta_up: float = 0.25
    beta_down: float = 0.08
    tau_max_s: float = 0.09
    max_rtt_ms: float = 200.0
    outlier_mult: float = 3.0
    tx_slot_offset_s: float = 0.0


class RTTDelayEstimator:

    def __init__(self, cfg: Optional[DelayCompConfig] = None):
        self.cfg = cfg or DelayCompConfig()
        self.tau_s = min(max(0.0, self.cfg.l_act_s + self.cfg.tx_slot_offset_s), self.cfg.tau_max_s)
        self.ema_rtt_ms: Optional[float] = None
        self.last_rtt_ms: float = float('nan')
        self.samples: int = 0

    def reset(self) -> None:
        self.tau_s = min(max(0.0, self.cfg.l_act_s + self.cfg.tx_slot_offset_s), self.cfg.tau_max_s)
        self.ema_rtt_ms = None
        self.last_rtt_ms = float('nan')
        self.samples = 0

    def update(self, rtt_ms: float) -> float:
        if not math.isfinite(rtt_ms) or rtt_ms < 0.0:
            return self.tau_s

        cfg = self.cfg
        rtt_clipped = min(float(rtt_ms), cfg.max_rtt_ms)
        if self.ema_rtt_ms is not None:
            spike_cap = max(50.0, cfg.outlier_mult * self.ema_rtt_ms)
            rtt_used = min(rtt_clipped, spike_cap)
            self.ema_rtt_ms = 0.85 * self.ema_rtt_ms + 0.15 * rtt_used
        else:
            rtt_used = rtt_clipped
            self.ema_rtt_ms = rtt_used

        self.last_rtt_ms = float(rtt_ms)
        self.samples += 1

        raw_tau = cfg.l_act_s + cfg.tx_slot_offset_s + rtt_used / 2000.0
        target_tau = max(0.0, min(cfg.tau_max_s, raw_tau))
        beta = cfg.beta_up if target_tau > self.tau_s else cfg.beta_down
        self.tau_s = (1.0 - beta) * self.tau_s + beta * target_tau
        return self.tau_s


@dataclass
class DelayIDResult:

    dead_time_s: float
    lag_tau_s: float
    gain: float
    bias: float
    mse: float
    r2: float
    sensitivity_rms: float
    reliable: bool


def _prepare_delay_id_arrays(
    u_t: Sequence[float],
    u_val: Sequence[float],
    y_t: Sequence[float],
    y_val: Sequence[float],
    min_excitation_std: float = 1e-4,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    ut = np.asarray(u_t, dtype=float)
    uv = np.asarray(u_val, dtype=float)
    yt = np.asarray(y_t, dtype=float)
    yv = np.asarray(y_val, dtype=float)

    mask_u = np.isfinite(ut) & np.isfinite(uv)
    mask_y = np.isfinite(yt) & np.isfinite(yv)
    ut, uv = ut[mask_u], uv[mask_u]
    yt, yv = yt[mask_y], yv[mask_y]
    if ut.size < 2 or yt.size < 2:
        raise ValueError('need at least 2 finite samples in both u and y')

    order_u = np.argsort(ut)
    ut, uv = ut[order_u], uv[order_u]
    order_y = np.argsort(yt)
    yt, yv = yt[order_y], yv[order_y]

    if float(np.std(uv)) < min_excitation_std:
        raise ValueError('insufficient input excitation in u_val to identify delay')
    return ut, uv, yt, yv


def _first_order_lag_filter(t_s: np.ndarray, u_sig: np.ndarray, tau_s: float) -> np.ndarray:
    if tau_s <= 0.0:
        return u_sig
    out = np.empty_like(u_sig)
    out[0] = u_sig[0]
    for m in range(1, u_sig.size):
        dt = float(t_s[m] - t_s[m - 1])
        if dt <= 0.0:
            out[m] = out[m - 1]
        else:
            a = math.exp(-dt / tau_s)
            out[m] = a * out[m - 1] + (1.0 - a) * 0.5 * (u_sig[m - 1] + u_sig[m])
    return out


def estimate_actuator_delay_offline(
    u_t: Sequence[float],
    u_val: Sequence[float],
    y_t: Sequence[float],
    y_val: Sequence[float],
    l_grid_s: Optional[Sequence[float]] = None,
    min_excitation_std: float = 1e-4,
) -> tuple[float, float]:
    ut, uv, yt, yv = _prepare_delay_id_arrays(
        u_t, u_val, y_t, y_val, min_excitation_std=min_excitation_std,
    )
    grid = (
        np.linspace(0.0, 0.25, 51)
        if l_grid_s is None
        else np.asarray(l_grid_s, dtype=float)
    )
    if grid.size == 0:
        raise ValueError('l_grid_s must not be empty')

    best_l = float(grid[0])
    best_mse = float('inf')
    for l_s in grid:
        t_query = yt - float(l_s)
        mask = (t_query >= ut[0]) & (t_query <= ut[-1])
        if np.count_nonzero(mask) < 5:
            continue
        u_interp = np.interp(t_query[mask], ut, uv)
        err = yv[mask] - u_interp
        mse = float(np.mean(err * err))
        if mse < best_mse:
            best_mse = mse
            best_l = float(l_s)

    if not math.isfinite(best_mse):
        raise ValueError('no overlapping finite samples across l_grid_s')
    return best_l, best_mse


def estimate_delay_with_lag(
    u_t: Sequence[float],
    u_val: Sequence[float],
    y_t: Sequence[float],
    y_val: Sequence[float],
    l_grid_s: Optional[Sequence[float]] = None,
    tau_grid_s: Optional[Sequence[float]] = None,
    min_excitation_std: float = 1e-4,
    min_r2: float = 0.5,
    min_sensitivity_rms: float = 1e-2,
) -> DelayIDResult:
    ut, uv, yt, yv = _prepare_delay_id_arrays(
        u_t, u_val, y_t, y_val, min_excitation_std=min_excitation_std,
    )
    l_grid = (
        np.linspace(0.0, 0.25, 51)
        if l_grid_s is None
        else np.asarray(l_grid_s, dtype=float)
    )
    tau_grid = (
        np.array([0.0, 0.02, 0.04, 0.06, 0.08, 0.12, 0.16, 0.22, 0.30], dtype=float)
        if tau_grid_s is None
        else np.asarray(tau_grid_s, dtype=float)
    )
    if l_grid.size == 0 or tau_grid.size == 0:
        raise ValueError('l_grid_s and tau_grid_s must not be empty')

    best_mse = float('inf')
    best_l = float(l_grid[0])
    best_tau = float(tau_grid[0])
    best_k = 1.0
    best_bias = 0.0
    best_y_var = 0.0
    best_mask: Optional[np.ndarray] = None

    for l_s in l_grid:
        t_query = yt - float(l_s)
        mask = (t_query >= ut[0]) & (t_query <= ut[-1])
        if np.count_nonzero(mask) < 5:
            continue
        t_m = yt[mask]
        y_m = yv[mask]
        u_d = np.interp(t_query[mask], ut, uv)
        y_mean = float(np.mean(y_m))
        dy = y_m - y_mean
        y_var = float(np.dot(dy, dy)) / float(y_m.size)

        for tau_s in tau_grid:
            f = _first_order_lag_filter(t_m, u_d, float(tau_s))
            f_mean = float(np.mean(f))
            df = f - f_mean
            var_f = float(np.dot(df, df))
            if var_f <= 1e-12:
                continue
            k = float(np.dot(df, dy)) / var_f
            bias = y_mean - k * f_mean
            err = y_m - (k * f + bias)
            mse = float(np.mean(err * err))
            if mse < best_mse:
                best_mse = mse
                best_l = float(l_s)
                best_tau = float(tau_s)
                best_k = k
                best_bias = bias
                best_y_var = y_var
                best_mask = mask

    if not math.isfinite(best_mse) or best_mask is None:
        raise ValueError('no overlapping finite samples across l_grid_s and tau_grid_s')

    dl = 0.005
    sens_mask = (
        best_mask
        & ((yt - (best_l + dl)) >= ut[0])
        & ((yt - (best_l - dl)) <= ut[-1])
    )
    if np.count_nonzero(sens_mask) >= 5:
        t_s = yt[sens_mask]
        u_p = np.interp(t_s - (best_l + dl), ut, uv)
        u_m = np.interp(t_s - (best_l - dl), ut, uv)
        f_p = _first_order_lag_filter(t_s, u_p, best_tau)
        f_m = _first_order_lag_filter(t_s, u_m, best_tau)
        z = best_k * (f_p - f_m) / (2.0 * dl)
        sens_rms = float(np.sqrt(np.mean(z * z)))
    else:
        sens_rms = 0.0

    r2 = (1.0 - best_mse / best_y_var) if best_y_var > 1e-12 else 0.0
    reliable = bool(r2 >= min_r2 and sens_rms >= min_sensitivity_rms and best_k > 0.0)
    return DelayIDResult(
        dead_time_s=best_l,
        lag_tau_s=best_tau,
        gain=best_k,
        bias=best_bias,
        mse=best_mse,
        r2=r2,
        sensitivity_rms=sens_rms,
        reliable=reliable,
    )


def _load_csv_signals(
    rc_csv: str,
    attitude_csv: Optional[str] = None,
    estimate_csv: Optional[str] = None,
    channel: str = 'pitch',
) -> tuple[list[float], list[float], list[float], list[float]]:
    u_t, u_val = [], []
    with open(rc_csv, newline='') as fh:
        for row in csv.DictReader(fh):
            if not row.get('t_recv'):
                continue
            aux4 = float(row.get('aux4') or 1000.0)
            if aux4 < 1300.0:
                continue
            t = float(row['t_recv'])
            if channel in ('roll', 'pitch'):
                stick = float(row[channel])
                u_val.append(mm.stick_to_angle_deg(stick))
            elif channel == 'throttle':
                stick = float(row['throttle'])
                u_val.append(mm.throttle_to_climb_cms(stick) / 100.0)
            else:
                raise ValueError(f'unsupported channel: {channel}')
            u_t.append(t)

    y_t, y_val = [], []
    if channel in ('roll', 'pitch'):
        if not attitude_csv:
            raise ValueError('attitude_csv is required for roll/pitch delay ID')
        col = 'roll_deg' if channel == 'roll' else 'pitch_deg'
        with open(attitude_csv, newline='') as fh:
            for row in csv.DictReader(fh):
                if row.get('t_recv') and row.get(col):
                    y_t.append(float(row['t_recv']))
                    y_val.append(float(row[col]))
    else:
        if not estimate_csv:
            raise ValueError('estimate_csv is required for throttle delay ID')
        with open(estimate_csv, newline='') as fh:
            for row in csv.DictReader(fh):
                if row.get('t_recv') and row.get('vz'):
                    y_t.append(float(row['t_recv']))
                    y_val.append(float(row['vz']))

    return u_t, u_val, y_t, y_val


def identify_delay_from_csv(
    rc_csv: str,
    attitude_csv: Optional[str] = None,
    estimate_csv: Optional[str] = None,
    channel: str = 'pitch',
) -> tuple[float, float]:
    u_t, u_val, y_t, y_val = _load_csv_signals(
        rc_csv, attitude_csv=attitude_csv, estimate_csv=estimate_csv, channel=channel,
    )
    return estimate_actuator_delay_offline(u_t, u_val, y_t, y_val)


def identify_delay_with_lag_from_csv(
    rc_csv: str,
    attitude_csv: Optional[str] = None,
    estimate_csv: Optional[str] = None,
    channel: str = 'pitch',
) -> DelayIDResult:
    u_t, u_val, y_t, y_val = _load_csv_signals(
        rc_csv, attitude_csv=attitude_csv, estimate_csv=estimate_csv, channel=channel,
    )
    return estimate_delay_with_lag(u_t, u_val, y_t, y_val)
