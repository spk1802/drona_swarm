from __future__ import annotations

import math
from typing import Optional, Sequence

import numpy as np


def _quintic_blend(tau: float) -> tuple[float, float, float]:
    tau = min(max(tau, 0.0), 1.0)
    s = 10.0 * tau ** 3 - 15.0 * tau ** 4 + 6.0 * tau ** 5
    ds = 30.0 * tau ** 2 - 60.0 * tau ** 3 + 30.0 * tau ** 4
    dds = 60.0 * tau - 180.0 * tau ** 2 + 120.0 * tau ** 3
    return s, ds, dds


def _smoothstep(tau: float) -> tuple[float, float, float]:
    tau = min(max(tau, 0.0), 1.0)
    return 3.0 * tau ** 2 - 2.0 * tau ** 3, 6.0 * tau * (1.0 - tau), 6.0 - 12.0 * tau


class TransitionTrajectory:

    def __init__(self, start_pos: Sequence[float], end_pos: Sequence[float], duration_s: float):
        if duration_s <= 0.0:
            raise ValueError('duration_s must be > 0')
        self.p0 = np.asarray(start_pos, dtype=float)
        self.p1 = np.asarray(end_pos, dtype=float)
        if self.p0.shape != (3,) or self.p1.shape != (3,):
            raise ValueError('start_pos and end_pos must be 3-vectors')
        self.delta = self.p1 - self.p0
        self.duration = float(duration_s)

    def __call__(self, gamma: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if gamma <= 0.0:
            return self.p0.copy(), np.zeros(3), np.zeros(3)
        if gamma >= self.duration:
            return self.p1.copy(), np.zeros(3), np.zeros(3)
        s, ds, dds = _quintic_blend(gamma / self.duration)
        return (
            self.p0 + s * self.delta,
            (ds / self.duration) * self.delta,
            (dds / (self.duration ** 2)) * self.delta,
        )

    def finished(self, gamma: float) -> bool:
        return gamma >= self.duration


class VerticalSineTrajectory:

    def __init__(
        self,
        center: Sequence[float],
        amplitude: float,
        frequency: float,
        cycles: float = 5.0,
        ramp_cycles: float = 1.0,
        phase_rad: float = 0.0,
    ):
        if len(center) != 3:
            raise ValueError('center must be [x, y, z]')
        if amplitude <= 0.0 or frequency <= 0.0:
            raise ValueError('amplitude and frequency must be > 0')
        if cycles < 0.0 or ramp_cycles < 0.0:
            raise ValueError('cycles and ramp_cycles must be >= 0')
        self.center = np.asarray(center, dtype=float)
        self.A = float(amplitude)
        self.f = float(frequency)
        self.w = 2.0 * math.pi * self.f
        self.t_ramp = float(ramp_cycles) / self.f
        self.continuous = cycles == 0.0
        self.duration = math.inf if self.continuous else (2.0 * float(ramp_cycles) + float(cycles)) / self.f
        self.phase = float(phase_rad)

    def envelope(self, gamma: float) -> tuple[float, float, float]:
        if self.t_ramp <= 0.0:
            return 1.0, 0.0, 0.0
        if gamma < self.t_ramp:
            e, de, dde = _smoothstep(gamma / self.t_ramp)
            return e, de / self.t_ramp, dde / (self.t_ramp ** 2)
        if not self.continuous and gamma > self.duration - self.t_ramp:
            e, de, dde = _smoothstep((self.duration - gamma) / self.t_ramp)
            return e, -de / self.t_ramp, dde / (self.t_ramp ** 2)
        return 1.0, 0.0, 0.0

    def __call__(self, gamma: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        g = min(max(float(gamma), 0.0), self.duration)
        e, de, dde = self.envelope(g)
        ang = self.w * g + self.phase
        s, c = math.sin(ang), math.cos(ang)
        pz = self.A * e * s
        vz = self.A * (de * s + e * self.w * c)
        az = self.A * (dde * s + 2.0 * de * self.w * c - e * (self.w ** 2) * s)
        pos = self.center.copy()
        pos[2] += pz
        vel = np.array([0.0, 0.0, vz], dtype=float)
        acc = np.array([0.0, 0.0, az], dtype=float)
        return pos, vel, acc

    def finished(self, gamma: float) -> bool:
        return gamma >= self.duration

    def peaks(self, n: int = 4000) -> tuple[float, float]:
        span = self.duration if not self.continuous else self.t_ramp + 2.0 / self.f
        vmax = amax = 0.0
        for k in range(n + 1):
            _, v, a = self(span * k / n)
            vmax = max(vmax, abs(float(v[2])))
            amax = max(amax, abs(float(a[2])))
        return vmax, amax


class _TransitionThenWave:

    def __init__(
        self,
        slot_pos: Sequence[float],
        wave: VerticalSineTrajectory,
        transition_s: float = 0.0,
        start_pos: Optional[Sequence[float]] = None,
    ):
        self.slot = np.asarray(slot_pos, dtype=float)
        self.wave = wave
        self.transition_s = max(0.0, float(transition_s))
        if start_pos is not None and self.transition_s > 0.0:
            self.trans = TransitionTrajectory(start_pos, self.slot, self.transition_s)
        else:
            self.trans = None
            self.transition_s = 0.0

    @property
    def duration(self) -> float:
        return self.transition_s + self.wave.duration

    def finished(self, gamma: float) -> bool:
        return gamma >= self.duration

    def __call__(self, gamma: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if self.trans is not None and gamma < self.transition_s:
            return self.trans(gamma)
        return self.wave(gamma - self.transition_s)


class LineWaveTrajectory(_TransitionThenWave):

    def __init__(
        self,
        n_drones: int,
        index: int,
        center: Sequence[float] = (0.0, 0.0, 1.0),
        spacing: float = 0.45,
        axis: str = 'y',
        amplitude: float = 0.20,
        frequency: float = 0.12,
        cycles: float = 5.0,
        ramp_cycles: float = 1.0,
        phase_step_rad: float = math.pi / 2.0,
        transition_s: float = 0.0,
        start_pos: Optional[Sequence[float]] = None,
    ):
        if not 0 <= index < n_drones:
            raise ValueError('index out of range')
        offset = (index - 0.5 * (n_drones - 1)) * float(spacing)
        slot = list(center)
        if axis == 'x':
            slot[0] += offset
        elif axis == 'y':
            slot[1] += offset
        else:
            raise ValueError("axis must be 'x' or 'y'")
        wave = VerticalSineTrajectory(
            slot,
            amplitude=amplitude,
            frequency=frequency,
            cycles=cycles,
            ramp_cycles=ramp_cycles,
            phase_rad=index * phase_step_rad,
        )
        super().__init__(slot, wave, transition_s=transition_s, start_pos=start_pos)


class CircleWaveTrajectory:

    def __init__(
        self,
        n_drones: int,
        index: int,
        center: Sequence[float] = (0.0, 0.0, 1.0),
        radius: float = 0.45,
        angular_speed: float = 0.0,
        amplitude: float = 0.20,
        frequency: float = 0.12,
        cycles: float = 5.0,
        ramp_cycles: float = 1.0,
        phase_step_rad: Optional[float] = None,
        transition_s: float = 0.0,
        start_pos: Optional[Sequence[float]] = None,
    ):
        if not 0 <= index < n_drones:
            raise ValueError('index out of range')
        self.center = np.asarray(center, dtype=float)
        self.radius = float(radius)
        self.theta0 = 2.0 * math.pi * index / float(n_drones)
        self.omega_orbit = float(angular_speed)
        step = (2.0 * math.pi / float(n_drones)) if phase_step_rad is None else float(phase_step_rad)
        self.wave = VerticalSineTrajectory(
            self.center,
            amplitude=amplitude,
            frequency=frequency,
            cycles=cycles,
            ramp_cycles=ramp_cycles,
            phase_rad=index * step,
        )
        slot0 = np.array([
            self.center[0] + self.radius * math.cos(self.theta0),
            self.center[1] + self.radius * math.sin(self.theta0),
            self.center[2],
        ], dtype=float)
        self.transition_s = max(0.0, float(transition_s))
        if start_pos is not None and self.transition_s > 0.0:
            self.trans = TransitionTrajectory(start_pos, slot0, self.transition_s)
        else:
            self.trans = None
            self.transition_s = 0.0

    @property
    def duration(self) -> float:
        return self.transition_s + self.wave.duration

    def finished(self, gamma: float) -> bool:
        return gamma >= self.duration

    def __call__(self, gamma: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if self.trans is not None and gamma < self.transition_s:
            return self.trans(gamma)
        g_wave = gamma - self.transition_s
        p_z, v_z, a_z = self.wave(g_wave)

        g_clamped = min(max(g_wave, 0.0), self.wave.duration)
        theta = self.theta0 + self.omega_orbit * g_clamped
        ct, st = math.cos(theta), math.sin(theta)

        pos = np.array([
            self.center[0] + self.radius * ct,
            self.center[1] + self.radius * st,
            p_z[2],
        ], dtype=float)
        vel = np.array([
            -self.radius * self.omega_orbit * st,
            self.radius * self.omega_orbit * ct,
            v_z[2],
        ], dtype=float)
        acc = np.array([
            -self.radius * (self.omega_orbit ** 2) * ct,
            -self.radius * (self.omega_orbit ** 2) * st,
            a_z[2],
        ], dtype=float)
        return pos, vel, acc


def build_formation_trajectories(
    pattern: str,
    n_slots: int,
    active_indices: Sequence[int],
    start_positions: Sequence[Optional[Sequence[float]]],
    *,
    center: Sequence[float] = (0.0, 0.0, 1.0),
    spacing: float = 0.45,
    axis: str = 'y',
    radius: float = 0.45,
    angular_speed: float = 0.0,
    amplitude: float = 0.20,
    frequency: float = 0.12,
    cycles: float = 5.0,
    ramp_cycles: float = 1.0,
    phase_step_rad: float = math.pi / 2.0,
    transition_s: float = 2.5,
    existing: Optional[Sequence] = None,
) -> list:
    k = len(active_indices)
    if k < 1:
        raise ValueError('active_indices must contain at least one drone')
    rank_of = {idx: rank for rank, idx in enumerate(active_indices)}
    trajs = []
    for idx in range(n_slots):
        if idx not in rank_of:
            if existing is not None and idx < len(existing):
                trajs.append(existing[idx])
            else:
                trajs.append(VerticalSineTrajectory(center=center, amplitude=0.0))
            continue
        rank = rank_of[idx]
        start_pos = start_positions[idx]
        if pattern == 'line_wave':
            t = LineWaveTrajectory(
                k, rank, center=center, spacing=spacing, axis=axis,
                amplitude=amplitude, frequency=frequency, cycles=cycles,
                ramp_cycles=ramp_cycles, phase_step_rad=phase_step_rad,
                transition_s=transition_s, start_pos=start_pos,
            )
        elif pattern == 'circle_wave':
            t = CircleWaveTrajectory(
                k, rank, center=center, radius=radius, angular_speed=angular_speed,
                amplitude=amplitude, frequency=frequency, cycles=cycles,
                ramp_cycles=ramp_cycles, phase_step_rad=phase_step_rad,
                transition_s=transition_s, start_pos=start_pos,
            )
        elif pattern == 'sine':
            t = VerticalSineTrajectory(
                center=center, amplitude=amplitude, frequency=frequency,
                cycles=cycles, ramp_cycles=ramp_cycles, phase_rad=rank * phase_step_rad,
            )
        else:
            raise ValueError(f"unknown pattern '{pattern}'")
        trajs.append(t)
    return trajs
