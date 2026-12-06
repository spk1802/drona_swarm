from collections import deque
from dataclasses import dataclass
from typing import Optional

import numpy as np

from .stats import chi2_ppf


@dataclass
class SensorSpec:

    name: str
    dim: int
    R_nom: np.ndarray
    adaptive: bool = True
    gate_p: float = 0.999
    scale_min: float = 0.25
    scale_max: float = 25.0
    window: int = 40
    min_samples: int = 20
    alpha: float = 0.15
    adapt_gate_mult: float = 3.0
    reset_idx: Optional[tuple] = None
    drives_q: bool = False


@dataclass
class EKFConfig:

    sigma_a_xy: float = 1.0
    sigma_a_z: float = 0.8
    sigma_bias: float = 0.02
    p0_pos: float = 0.1
    p0_vel: float = 0.5
    p0_bias: float = 0.2
    q_adapt: bool = True
    q_scale_min: float = 0.25
    q_scale_max: float = 8.0
    nis_window: int = 60
    q_check_every: int = 30
    reject_reset_count: int = 10
    reacq_gap: float = 0.3
    reacq_speed: float = 0.8
    reacq_gap_max: float = 5.0
    reacq_vel_std: float = 0.5
    history_s: float = 0.6
    latency_comp: bool = True


@dataclass
class Measurement:

    name: str
    t: float
    z: np.ndarray
    model: object
    R_nom: Optional[np.ndarray] = None
    reacq_gap: float = 0.0


@dataclass
class UpdateResult:

    accepted: bool
    reason: str = 'ok'
    nis: float = float('nan')
    innovation: Optional[np.ndarray] = None


def _F(dt):
    F = np.eye(9)
    F[0, 3] = F[1, 4] = F[2, 5] = dt
    F[0, 6] = F[1, 7] = F[2, 8] = -0.5 * dt ** 2
    F[3, 6] = F[4, 7] = F[5, 8] = -dt
    return F


def _Q(dt, s_xy, s_z, s_bias, scale):
    Q = np.zeros((9, 9))
    for i, s in enumerate((s_xy, s_xy, s_z)):
        v = s * s * scale
        Q[i, i] = v * dt ** 4 / 4.0
        Q[i, i + 3] = Q[i + 3, i] = v * dt ** 3 / 2.0
        Q[i + 3, i + 3] = v * dt ** 2
        Q[i + 6, i + 6] = s_bias * s_bias * dt
    return Q


class AdaptiveEKF:


    def __init__(self, sensors, cfg: EKFConfig, x0, t0):
        self.cfg = cfg
        self.sensors = {s.name: s for s in sensors}
        self.t = float(t0)
        self.x = np.zeros(9)
        x0 = np.asarray(x0, float)
        self.x[: min(len(x0), self.x.size)] = x0[: self.x.size]
        self.P = np.diag(
            [cfg.p0_pos ** 2] * 3
            + [cfg.p0_vel ** 2] * 3
            + [cfg.p0_bias ** 2] * 3
        )
        self.accel = np.zeros(3)
        self.q_scale = 1.0

        self.scale = {n: np.ones(s.dim) for n, s in self.sensors.items()}
        self._win = {n: deque(maxlen=s.window) for n, s in self.sensors.items()}
        self._nis = {n: deque(maxlen=cfg.nis_window) for n in self.sensors}
        self._nupd = dict.fromkeys(self.sensors, 0)
        self.rej_run = dict.fromkeys(self.sensors, 0)
        self.n_rejected = dict.fromkeys(self.sensors, 0)
        self.n_accepted = dict.fromkeys(self.sensors, 0)
        self.last_accept_t = {n: None for n in self.sensors}

        self._log = deque()
        self._base = None
        self._set_base()

    def _set_base(self):
        self._base = (self.t, self.x.copy(), self.P.copy(), self.accel.copy())

    def _push(self, entry):
        entry.update(
            t=self.t, x=self.x.copy(), P=self.P.copy(),
            accel=self.accel.copy())
        self._log.append(entry)
        while self._log and self._log[0]['t'] < self.t - self.cfg.history_s:
            e = self._log.popleft()
            self._base = (e['t'], e['x'], e['P'], e['accel'])

    def _propagate(self, dt):
        a = self.accel
        self.x = _F(dt) @ self.x
        self.x[0:3] += 0.5 * a * dt * dt
        self.x[3:6] += a * dt
        F = _F(dt)
        self.P = F @ self.P @ F.T + _Q(
            dt, self.cfg.sigma_a_xy, self.cfg.sigma_a_z,
            self.cfg.sigma_bias, self.q_scale)

    def advance(self, t, new_accel=None):
        if t > self.t:
            self._propagate(t - self.t)
            self.t = t
        if new_accel is not None and t >= self.t - 1e-9:
            self.accel = np.asarray(new_accel, float).copy()
            self._push({'kind': 'accel', 'a': self.accel.copy()})

    def update(
        self, meas: Measurement, adapt=True, _replay=False
    ) -> UpdateResult:
        if not self.cfg.latency_comp and not _replay:
            meas = Measurement(
                meas.name, max(meas.t, self.t), meas.z, meas.model, meas.R_nom, meas.reacq_gap)
        if meas.t < self.t - 1e-9 and not _replay:
            return self._update_out_of_sequence(meas)
        if not _replay:
            spec = self.sensors[meas.name]
            last = self.last_accept_t[meas.name]
            if spec.reset_idx is not None and last is not None and self.cfg.reacq_gap > 0.0:
                gap = meas.t - last
                g = min(gap, self.cfg.reacq_gap_max) if gap > self.cfg.reacq_gap else 0.0
                meas = Measurement(meas.name, meas.t, meas.z, meas.model, meas.R_nom, g)
        self.advance(max(meas.t, self.t))
        res = self._apply(meas, adapt and not _replay, _replay)
        if res.accepted and res.reason == 'ok':
            self._push({'kind': 'meas', 'meas': meas})
        return res

    def _update_out_of_sequence(self, meas):
        if meas.t < self._base[0] - 1e-9:
            return UpdateResult(False, 'too_old')
        entries = list(self._log)
        k = sum(1 for e in entries if e['t'] <= meas.t)
        keep, later = entries[:k], entries[k:]
        t_now = self.t
        if keep:
            e = keep[-1]
            self.t = e['t']
            self.x, self.P = e['x'].copy(), e['P'].copy()
            self.accel = e['accel'].copy()
        else:
            self.t = self._base[0]
            self.x, self.P = self._base[1].copy(), self._base[2].copy()
            self.accel = self._base[3].copy()
        self._log = deque(keep)
        res = self.update(meas, adapt=True)
        for e in later:
            if e['kind'] == 'accel':
                self.advance(e['t'], e['a'])
            else:
                self.update(e['meas'], adapt=False, _replay=True)
        self.advance(t_now)
        return res

    def _apply(self, meas, adapt, replay) -> UpdateResult:
        name = meas.name
        spec = self.sensors[name]
        nominal = spec.R_nom if meas.R_nom is None else meas.R_nom
        Rn = np.maximum(np.asarray(nominal, float), 1e-12)
        R = np.diag(Rn * self.scale[name])
        z = np.asarray(meas.z, float)
        if meas.reacq_gap > 0.0:
            sp = self.cfg.reacq_speed * meas.reacq_gap
            vmin = self.cfg.reacq_vel_std ** 2
            for i in spec.reset_idx:
                self.P[i, i] += sp * sp
                self.P[i + 3, i + 3] = max(self.P[i + 3, i + 3], vmin)
        H = meas.model.H(self.x)
        nu = z - meas.model.h(self.x)
        HPH = H @ self.P @ H.T
        S = HPH + R
        try:
            Sinv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return UpdateResult(False, 'singular')
        nis = float(nu @ Sinv @ nu)
        if not np.isfinite(nis):
            return UpdateResult(False, 'nan')

        gate = chi2_ppf(spec.gate_p, spec.dim)
        adapt_limit = spec.adapt_gate_mult * gate
        if not replay and adapt and spec.adaptive and nis <= adapt_limit:
            self._win[name].append((nu ** 2 / Rn, np.diag(HPH) / Rn))
            self._adapt(spec)

        if nis > gate:
            if replay:
                return UpdateResult(False, 'gated', nis, nu)
            self.n_rejected[name] += 1
            self.rej_run[name] += 1
            should_reset = (
                spec.reset_idx is not None
                and self.rej_run[name] >= self.cfg.reject_reset_count)
            if should_reset:
                self._reset(spec, z, Rn)
                return UpdateResult(True, 'reset', nis, nu)
            return UpdateResult(False, 'gated', nis, nu)

        K = self.P @ H.T @ Sinv
        self.x = self.x + K @ nu
        I_KH = np.eye(self.x.size) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)

        if not replay:
            self.rej_run[name] = 0
            self.n_accepted[name] += 1
            self.last_accept_t[name] = meas.t
            self._nis[name].append(nis)
            self._nupd[name] += 1
            if adapt and self.cfg.q_adapt and spec.drives_q:
                self._adapt_q(spec)
        return UpdateResult(True, 'ok', nis, nu)

    def _adapt(self, spec):
        w = self._win[spec.name]
        if len(w) < spec.min_samples:
            return
        nu2 = np.mean([a for a, _ in w], axis=0)
        hph = np.mean([b for _, b in w], axis=0)
        s_hat = np.clip(nu2 - hph, spec.scale_min, spec.scale_max)
        s = (1.0 - spec.alpha) * self.scale[spec.name] + spec.alpha * s_hat
        self.scale[spec.name] = np.clip(s, spec.scale_min, spec.scale_max)

    def _adapt_q(self, spec):
        n = len(self._nis[spec.name])
        too_few = n < self.cfg.nis_window // 2
        off_cycle = self._nupd[spec.name] % self.cfg.q_check_every
        if too_few or off_cycle:
            return
        avg = float(np.mean(self._nis[spec.name]))
        lo = chi2_ppf(0.025, n * spec.dim) / n
        hi = chi2_ppf(0.975, n * spec.dim) / n
        s = self.scale[spec.name]
        if avg > hi and s.max() >= 0.95 * spec.scale_max:
            self.q_scale = min(self.q_scale * 1.2, self.cfg.q_scale_max)
        elif avg < lo and s.min() <= 1.05 * spec.scale_min:
            self.q_scale = max(self.q_scale / 1.2, self.cfg.q_scale_min)

    def _reset(self, spec, z, Rn):
        for r, i in enumerate(spec.reset_idx):
            self.x[i] = z[r]
            self.x[i + 3] = 0.0
            self.P[i, :] = 0.0
            self.P[:, i] = 0.0
            self.P[i + 3, :] = 0.0
            self.P[:, i + 3] = 0.0
            self.P[i, i] = self.cfg.p0_pos ** 2
            self.P[i + 3, i + 3] = self.cfg.p0_vel ** 2
        self.rej_run[spec.name] = 0
        self.last_accept_t[spec.name] = self.t
        self._log.clear()
        self._set_base()

    @property
    def pos(self):
        return self.x[0:3].copy()

    @property
    def vel(self):
        return self.x[3:6].copy()

    @property
    def accel_bias(self):
        return self.x[6:9].copy()

    def pos_std(self):
        return np.sqrt(np.maximum(np.diag(self.P)[0:3], 0.0))

    def nis_stats(self, name):
        n = len(self._nis[name])
        if n == 0:
            return float('nan'), float('nan'), float('nan'), 0
        dim = self.sensors[name].dim
        return (float(np.mean(self._nis[name])), chi2_ppf(0.025, n * dim) / n,
                chi2_ppf(0.975, n * dim) / n, n)
