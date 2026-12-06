import math
from dataclasses import replace

import numpy as np
import pytest

from drona_controller.formation import vf_cbf as vc


def _integrate(field, P, dt=0.02, T=25.0):
    P = np.array(P, float)
    for _ in range(int(T / dt)):
        P = P + field(P) * dt
    return P


def test_line_field_drives_cross_track_to_zero():
    cfg = replace(vc.VFConfig(), formation='line', line_dir=(0.0, 1.0), z0=0.9)
    P0 = np.array([[0.5, -0.8, 0.35], [-0.4, -0.1, 0.35], [0.3, 0.4, 0.35], [-0.5, 0.9, 0.35]])
    slots = vc.assign_line_slots(P0, cfg)
    P = _integrate(lambda P: vc.vf_line(P, slots, cfg)[0], P0)
    _, e = vc.vf_line(P, slots, cfg)
    assert np.abs(e).max() < 0.01
    assert np.abs(P[:, 2] - 0.9).max() < 0.01
    assert np.abs(np.sort(P[:, 1]) - np.array([-0.9, -0.3, 0.3, 0.9])).max() < 0.01
    V, _ = vc.vf_line(P0, slots, cfg)
    assert np.linalg.norm(V, axis=1).max() <= cfg.v_tot + 1e-9


def test_circle_field_drives_distance_to_radius():
    for field in ('atan', 'arccos'):
        cfg = replace(vc.VFConfig(), formation='circle', circle_field=field, z0=0.9)
        P0 = np.array([[0.05, 0.02, 0.35], [0.9, 0.3, 0.35], [-0.3, -0.9, 0.35], [-0.1, 0.6, 0.35]])
        k = vc.assign_circle_slots(P0, cfg)
        assert sorted(k) == [0, 1, 2, 3]
        P = _integrate(lambda P: vc.vf_circle(P, k, cfg)[0], P0)
        _, e = vc.vf_circle(P, k, cfg)
        assert np.abs(e).max() < 0.01, field
        goals = vc.slot_positions(cfg, k, 4)
        assert np.linalg.norm(P - goals, axis=1).max() < 0.02, field


def test_cbf_keeps_head_on_pair_safe():
    for offset in (0.0, 0.02):
        cbf = vc.CBFConfig(box=(5.0, 5.0), z_max=5.0)
        f = vc.CBFFilter(2, cbf)
        P = np.array([[offset, -0.8, 0.9], [0.0, 0.8, 0.9]])
        dt, h_min = 0.02, np.inf
        for _ in range(400):
            V_ref = np.array([[0.0, 0.3, 0.0], [0.0, -0.3, 0.0]])
            v, ok, _, _ = f.solve(P, V_ref)
            assert ok
            P = P + v * dt
            h_min = min(h_min, float(np.sum((P[0] - P[1]) ** 2) - cbf.d_s ** 2))
        assert h_min >= -1e-4, (offset, h_min)


def test_qp_returns_vf_when_far_apart():
    cbf = vc.CBFConfig()
    f = vc.CBFFilter(4, cbf)
    P = np.array([[0.0, -0.9, 0.9], [0.0, -0.3, 0.9], [0.0, 0.3, 0.9], [0.0, 0.9, 0.9]])
    V = np.array([[0.1, 0.05, 0.0], [-0.1, 0.0, 0.02], [0.05, -0.05, 0.0], [0.0, 0.0, -0.1]])
    v, ok, t, act = f.solve(P, V)
    assert ok and act == 0
    assert np.abs(v - V).max() < 1e-4
    assert t < 0.05


def test_slot_ordering_keeps_along_line_order():
    cfg = replace(vc.VFConfig(), formation='line', line_dir=(0.0, 1.0), delta=0.6)
    rng = np.random.default_rng(3)
    for _ in range(20):
        P = np.column_stack([rng.uniform(-0.5, 0.5, 5), rng.uniform(-1, 1, 5), np.zeros(5)])
        s_slot = vc.assign_line_slots(P, cfg)
        order = np.argsort(P[:, 1])
        assert np.all(np.diff(s_slot[order]) > 0)
        assert np.allclose(np.sort(s_slot), (np.arange(5) - 2) * 0.6)


def test_carrot_integrates_and_resets_when_drifted():
    P0 = np.zeros((2, 3))
    c = vc.Carrot(P0, dt=0.02, reset_dist=0.15)
    v = np.array([[0.2, 0.0, 0.0], [0.0, 0.1, 0.0]])
    for _ in range(10):
        p, vv, a = c.step(v, P0)
    assert np.allclose(vv, v)
    assert c.resets == 0 and np.allclose(p[0], [0.04, 0.0, 0.0])
    meas = np.array([[0.0, 0.0, 0.0], [0.0, 0.02, 0.0]])
    c.p[0] = [0.2, 0.0, 0.0]
    p, _, _ = c.step(v, meas)
    assert c.resets == 1
    assert np.allclose(p[0], meas[0] + v[0] * 0.02)
    assert np.allclose(p[1], [0.0, 0.022, 0.0])


def test_deadlock_rotation_is_right_hand():
    V = np.array([[1.0, 0.0, 0.3]])
    R = vc.rot_z(V, math.radians(30))
    assert R[0, 1] > 0 and abs(np.linalg.norm(R[0, :2]) - 1.0) < 1e-12 and R[0, 2] == 0.3


def _cross(a, b, c, d):
    def o(p, q, r):
        return np.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]))
    return o(a, b, c) * o(a, b, d) < 0 and o(c, d, a) * o(c, d, b) < 0


def _ring(cfg, n):
    r = vc.circle_radius(cfg, n)
    phi = cfg.theta0 + 2 * np.pi * np.arange(n) / n
    return np.asarray(cfg.center) + r * np.stack([np.cos(phi), np.sin(phi)], 1)


def test_circle_slots_shortest_total_distance_and_no_crossing():
    from itertools import permutations
    rng = np.random.default_rng(3)
    for trial in range(500):
        n = int(rng.integers(2, 6))
        cfg = replace(vc.VFConfig(), formation='circle', radius=0.5, center=(0.05, 0.0), z0=0.9)
        P = np.column_stack([rng.uniform(-0.55, 0.55, n), rng.uniform(-1.0, 1.0, n), np.full(n, 0.35)])
        k = vc.assign_circle_slots(P, cfg)
        assert sorted(k) == list(range(n))
        S = _ring(cfg, n)
        cost = lambda perm: sum(np.linalg.norm(P[i, :2] - S[perm[i]]) for i in range(n))  # noqa: E731
        best = min(cost(p) for p in permutations(range(n)))
        assert cost(k) == pytest.approx(best, abs=1e-9), trial
        for i in range(n):
            for j in range(i + 1, n):
                assert not _cross(P[i, :2], S[k[i]], P[j, :2], S[k[j]]), (trial, i, j)


def test_circle_slots_distance_beats_angle():
    cfg = replace(vc.VFConfig(), formation='circle', radius=0.5, center=(0.0, 0.0), z0=0.9)
    P = np.array([[0.05, 0.02, 0.35], [0.45, -0.30, 0.35]])
    k = vc.assign_circle_slots(P, cfg)
    S = _ring(cfg, 2)
    d = sum(np.linalg.norm(P[i, :2] - S[k[i]]) for i in range(2))
    d_swap = sum(np.linalg.norm(P[i, :2] - S[1 - k[i]]) for i in range(2))
    assert d <= d_swap
    assert list(k) == [1, 0]


def test_box_walls_switch_off_but_ceiling_and_pairs_stay():
    P = np.array([[0.70, 0.0, 0.9], [-0.30, 0.0, 0.9]])
    V_ref = np.array([[0.2, 0.0, 0.0], [0.0, 0.0, 0.0]])
    on = vc.CBFFilter(2, vc.CBFConfig(box=(0.6, 1.0), z_max=1.0, gamma_box=2.0, v_max=1.0))
    off = vc.CBFFilter(2, vc.CBFConfig(box=(0.6, 1.0), z_max=1.0, gamma_box=2.0, v_max=1.0, box_on=False))
    v_on, ok1, _, _ = on.solve(P, V_ref)
    v_off, ok2, _, _ = off.solve(P, V_ref)
    assert ok1 and ok2
    assert v_on[0, 0] <= -2.0 * 0.10 + 1e-3
    assert v_off[0, 0] == pytest.approx(0.2, abs=1e-3)
    Pz = np.array([[0.0, 0.0, 1.05], [0.0, 0.8, 0.9]])
    v, ok, _, _ = off.solve(Pz, np.array([[0.0, 0.0, 0.3], [0.0, 0.0, 0.0]]))
    assert ok and v[0, 2] <= -2.0 * 0.05 + 1e-3
    Pp = np.array([[0.0, 0.0, 0.9], [0.30, 0.0, 0.9]])
    v, ok, _, _ = off.solve(Pp, np.array([[0.3, 0.0, 0.0], [-0.3, 0.0, 0.0]]))
    assert ok and v[0, 0] - v[1, 0] <= 1e-3
