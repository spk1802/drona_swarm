import math
from dataclasses import replace

import numpy as np
import pytest

from drona_controller.control.smc_law import DEFAULT, Notch, SMCLaw
from drona_controller.formation.planner import swarm_line_sim as sls
from drona_controller.formation.wave_leader import (WaveLeader, WaveParams, assign_slots, camera_view,
                                                        circle_radius, circle_slots, line_slots,
                                                        stretch_period, validate)


def test_smc_signs():
    law = SMCLaw(DEFAULT)
    pitch, roll, vz, _ = law.step(0.02, (0, 0, 0.8), (0, 0, 0), 0.0, (0.2, 0, 0.9), (0, 0, 0), (0, 0, 0))
    assert pitch > 0 and abs(roll) < 1e-9 and vz > 0
    law.reset()
    _, roll, _, _ = law.step(0.02, (0, 0, 0.9), (0, 0, 0), 0.0, (0, 0.2, 0.9), (0, 0, 0), (0, 0, 0))
    assert roll < 0
    law.reset()
    pitch, roll, _, _ = law.step(0.02, (0, 0, 0.9), (0, 0, 0), math.pi / 2, (0.2, 0, 0.9), (0, 0, 0), (0, 0, 0))
    assert roll > 0 and abs(pitch) < 1e-6


def test_smc_limits_and_antiwindup():
    law = SMCLaw(DEFAULT)
    for _ in range(500):
        pitch, roll, vz, _ = law.step(0.02, (0, 0, 0.2), (0, 0, 0), 0.0, (5, 5, 1.5), (0, 0, 0), (0, 0, 0))
    assert vz <= DEFAULT.max_climb + 1e-9
    assert math.hypot(pitch, roll) <= DEFAULT.max_tilt_deg + 0.5
    assert law.iz == 0.0 and law.ix == 0.0


def test_line_slots_and_assignment():
    s = line_slots(4, (0, 0), 90.0, 0.6)
    assert abs(s[0][1] + 0.9) < 1e-9 and abs(s[3][1] - 0.9) < 1e-9 and abs(s[0][0]) < 1e-9
    pos = {'pluto_1': (0.0, 0.95), 'pluto_2': (0.0, -0.85), 'pluto_3': (0.1, 0.3), 'pluto_4': (0.0, -0.3)}
    a = assign_slots(pos, s)
    assert a == {'pluto_1': 3, 'pluto_2': 0, 'pluto_3': 2, 'pluto_4': 1}


def test_wave_leader_phases_and_derivatives():
    p = WaveParams()
    slots = dict(zip(['a', 'b', 'c', 'd'], line_slots(4, (0, 0), 90.0, 0.6)))
    assert validate(p, slots) == []
    L = WaveLeader(p, slots)
    perfect = lambda: {d: L.ref(d).pos for d in L.ids}   # noqa: E731
    dt, t = 0.02, 0.0
    while L.phase == 'HOLD':
        L.step(dt, perfect())
        t += dt
    assert abs(t - p.settle_time) < 0.05
    zs = []
    while L.phase == 'TASK':
        r0, full0 = L.ref('b'), L.ramp == 1.0 and L.ramp_rate == 0.0
        L.step(dt, perfect())
        r1 = L.ref('b')
        zs.append(r1.z)
        if L.phase == 'TASK' and full0 and L.ramp == 1.0 and L.ramp_rate == 0.0:
            assert abs((r1.z - r0.z) / dt - 0.5 * (r0.vz + r1.vz)) < 0.01
        t += dt
    assert L.phase == 'DONE'
    assert abs(L.t_L - p.duration) < 0.3
    assert max(zs) <= p.z0 + p.amp + 1e-6 and min(zs) >= p.z0 - p.amp - 1e-6


def test_sigma_slows_for_error_and_pauses_for_separation():
    p = WaveParams()
    slots = dict(zip(['a', 'b'], line_slots(2, (0, 0), 90.0, 0.6)))
    L = WaveLeader(p, slots)
    L.phase, L.ramp, L.t_task = 'TASK', 1.0, p.ramp_time
    pos = {d: L.ref(d).pos for d in L.ids}
    pos['a'] = (pos['a'][0] + 0.1, pos['a'][1], pos['a'][2])
    L.step(0.02, pos)
    assert abs(L.sigma - 1.0 / (1.0 + p.k_sigma * 0.1)) < 1e-6
    L.step(0.02, {'a': (0, 0, 0.9), 'b': (0, 0.2, 0.9)})
    assert L.paused_sep and L.sigma == 0.0


def test_period_stretch_and_validate():
    p = WaveParams(period=4.0)
    slots = dict(zip(['a', 'b'], line_slots(2, (0, 0), 90.0, 0.6)))
    assert any('vertical' in m for m in validate(p, slots, max_descent=0.30))
    p.period = stretch_period(p, 0.30)
    assert validate(p, slots, max_descent=0.30) == []
    assert any('lowest' in m for m in validate(WaveParams(z0=0.5), slots))


def test_notch_unit_dc_gain_and_attenuates_resonance():
    n = Notch(7.6, 0.12, 0.7, 0.02)
    y = [n(1.0) for _ in range(500)]
    assert abs(y[-1] - 1.0) < 1e-6
    n.reset()
    amp = 0.0
    for k in range(1500):
        out = n(math.sin(7.6 * k * 0.02))
        if k > 1000:
            amp = max(amp, abs(out))
    assert amp < 0.25


def test_wave_waits_for_altitude():
    p = WaveParams()
    slots = dict(zip(['a', 'b'], line_slots(2, (0, 0), 90.0, 0.6)))
    L = WaveLeader(p, slots)
    low = {d: (slots[d][0], slots[d][1], p.z0 - 0.08) for d in L.ids}
    for _ in range(int(3 * p.settle_time / 0.02)):
        L.step(0.02, low)
    assert L.phase == 'HOLD' and abs(L.hold_err[1] - 0.08) < 1e-9
    at = {d: (slots[d][0], slots[d][1], p.z0 - 0.01) for d in L.ids}
    for _ in range(int(p.settle_time / 0.02) + 2):
        L.step(0.02, at)
    assert L.phase == 'TASK'


def _circle(n=4, delta=0.6, **kw):
    r = circle_radius(n, delta)
    names = [f'pluto_{k + 1}' for k in range(n)]
    slots = dict(zip(names, circle_slots(n, (0.0, 0.0), r)))
    return WaveParams(shape='circle', **kw), slots, {d: k for k, d in enumerate(names)}


def test_circle_slots_match_planner():
    for n in (4, 6):
        cfg = replace(sls.Config(), n_drones=n, formation='circle', delta=0.6,
                      line_center=(0.1, -0.2, 0.9))
        G = sls.formation_goals(cfg)
        ours = np.array(circle_slots(n, (0.1, -0.2), circle_radius(n, 0.6)))
        assert np.allclose(ours, G[:, :2], atol=1e-12)
        assert abs(circle_radius(n, 0.6) - sls.circle_radius(cfg)) < 1e-12
    assert abs(circle_radius(4, 0.6) - 0.4243) < 1e-4


def _check_derivatives(p, slots, index):
    L = WaveLeader(p, slots, index)
    perfect = lambda: {d: L.ref(d).pos for d in L.ids}   # noqa: E731
    while L.phase == 'HOLD':
        L.step(0.02, perfect())
    dt, checked = 0.002, 0
    while L.phase == 'TASK':
        full0 = L.ramp == 1.0 and L.ramp_rate == 0.0
        r0 = {d: L.ref(d) for d in L.ids}
        L.step(dt, perfect())
        if L.phase == 'TASK' and full0 and L.ramp == 1.0 and L.ramp_rate == 0.0:
            assert abs(L.sigma - 1.0) < 1e-9
            for d in L.ids:
                r1 = L.ref(d)
                for c in range(3):
                    assert abs((r1.pos[c] - r0[d].pos[c]) / dt - 0.5 * (r0[d].vel[c] + r1.vel[c])) < 1e-3
                    assert abs((r1.vel[c] - r0[d].vel[c]) / dt - 0.5 * (r0[d].acc[c] + r1.acc[c])) < 1e-3
            checked += 1
    assert checked > 1000 and L.phase == 'DONE'
    return L


def test_circle_refs_derivatives_rotating_and_static():
    p, slots, idx = _circle(circle_period=30.0)
    assert validate(p, slots, idx) == []
    L = _check_derivatives(p, slots, idx)
    r = circle_radius(4, 0.6)
    for d in L.ids:
        x, y, _ = L.ref(d).pos
        assert abs(math.hypot(x, y) - r) < 1e-9
    turned = 2 * math.pi * L.t_L / 30.0
    psi = math.atan2(L.ref('pluto_1').y, L.ref('pluto_1').x)
    assert turned > 3.0 and abs(math.remainder(psi - turned, 2 * math.pi)) < 1e-9
    p, slots, idx = _circle(circle_period=0.0)
    assert validate(p, slots, idx) == []
    L = _check_derivatives(p, slots, idx)
    for d in L.ids:
        assert math.dist(L.ref(d).pos[:2], slots[d]) < 1e-12 and L.ref(d).vx == 0.0
    p, slots, idx = _circle(circle_period=30.0, ccw=False)
    L = _check_derivatives(p, slots, idx)
    psi = math.atan2(L.ref('pluto_1').y, L.ref('pluto_1').x)
    assert abs(math.remainder(psi + 2 * math.pi * L.t_L / 30.0, 2 * math.pi)) < 1e-9


def test_circle_wave_waits_for_altitude():
    p, slots, idx = _circle()
    L = WaveLeader(p, slots, idx)
    low = {d: (slots[d][0], slots[d][1], p.z0 - 0.08) for d in L.ids}
    for _ in range(int(3 * p.settle_time / 0.02)):
        L.step(0.02, low)
    assert L.phase == 'HOLD' and L.t_L == 0.0 and abs(L.hold_err[1] - 0.08) < 1e-9
    for d in L.ids:
        assert math.dist(L.ref(d).pos[:2], slots[d]) < 1e-12
    at = {d: (slots[d][0], slots[d][1], p.z0 - 0.01) for d in L.ids}
    for _ in range(int(p.settle_time / 0.02) + 2):
        L.step(0.02, at)
    assert L.phase == 'TASK'


def test_circle_validate_rejects_fast_ring_small_radius_and_view():
    p, slots, idx = _circle(circle_period=3.0)
    assert any('ring speed' in m for m in validate(p, slots, idx))
    p, slots, idx = _circle(delta=0.35)
    assert any('apart' in m for m in validate(p, slots, idx))
    p, slots, idx = _circle()
    view = camera_view(p.z0 + p.amp)
    assert abs(view[0] - 0.7206) < 1e-3 and abs(view[1] - 1.2810) < 1e-3
    assert validate(p, slots, idx, view_half=view) == []
    big = {d: (1.6 * x, 1.6 * y) for d, (x, y) in slots.items()}
    assert any('camera view' in m for m in validate(p, big, idx, view_half=view))


def _run_task(L, dt=0.02, lag=None, steps=None):
    rates, k = [], 0
    while L.phase != 'DONE' and (steps is None or k < steps):
        pos = {}
        for d in L.ids:
            if lag and d == lag[0] and L.phase == 'TASK':
                t_L, _ = L._clock(d)
                pos[d] = L.path(d, max(0.0, t_L - lag[1]))[0]
            else:
                pos[d] = L.ref(d).pos
        L.step(dt, pos)
        if L.phase == 'TASK':
            rates.append(dict(L.rate))
        k += 1
    return rates


def test_tcpf_perfect_tracking_runs_like_the_leader_clock():
    slots = dict(zip(['a', 'b', 'c', 'd'], line_slots(4, (0, 0), 90.0, 0.6)))
    p = WaveParams(clock='tcpf')
    assert validate(p, slots) == []
    L = WaveLeader(p, slots)
    rates = _run_task(L)
    assert L.phase == 'DONE' and abs(L.t_L - p.duration) < 0.5
    assert L.spread < 0.005
    assert max(max(r.values()) for r in rates) <= 1.0 + 1e-9


def test_tcpf_lagging_drone_slows_everybody_and_rate_stays_in_bounds():
    p, slots, idx = _circle(circle_period=26.2, amp=0.3, period=10.47, clock='tcpf')
    L = WaveLeader(p, slots, idx)
    lagger = sorted(slots)[1]
    rates = _run_task(L, lag=(lagger, 0.6), steps=int((p.settle_time + 8.0) / 0.02))
    late = rates[-50:]
    others = [d for d in L.ids if d != lagger]
    assert all(np.mean([r[d] for r in late]) < 0.997 for d in L.ids)
    assert all(L.tl[lagger] < L.tl[d] for d in others)
    assert L.spread < 0.2
    assert min(min(r.values()) for r in rates) >= 0.0 and max(max(r.values()) for r in rates) <= 1.0 + 1e-9


def test_tcpf_side_offset_does_not_slow_the_wave():
    slots = dict(zip(['a', 'b'], line_slots(2, (0, 0), 90.0, 0.6)))
    L = WaveLeader(WaveParams(clock='tcpf'), slots)
    L.phase, L.ramp, L.t_task = 'TASK', 1.0, 2.0
    L.sync.reset(0.0, 1.0)
    for _ in range(100):
        pos = {d: L.ref(d).pos for d in L.ids}
        pos['a'] = (pos['a'][0] + 0.1, pos['a'][1], pos['a'][2])
        L.step(0.02, pos)
    assert min(L.rate.values()) > 0.99


def test_tcpf_separation_pause_holds_every_clock():
    slots = dict(zip(['a', 'b'], line_slots(2, (0, 0), 90.0, 0.6)))
    L = WaveLeader(WaveParams(clock='tcpf'), slots)
    L.phase, L.ramp, L.t_task = 'TASK', 1.0, 2.0
    L.sync.reset(1.0, 1.0)
    L.tl = {d: 1.0 for d in L.ids}
    L.step(0.02, {'a': (0, 0, 0.9), 'b': (0, 0.2, 0.9)})
    assert L.paused_sep and all(r == 0.0 for r in L.rate.values())
    assert all(abs(t - 1.0) < 1e-9 for t in L.tl.values())


def test_tcpf_path_derivatives_match_finite_differences():
    p, slots, idx = _circle(circle_period=26.2, amp=0.3, period=10.47, clock='tcpf')
    L = WaveLeader(p, slots, idx)
    L.ramp = 1.0
    d, g, h = sorted(slots)[2], 3.7, 1e-4
    p0, dp, d2p = L.path(d, g)
    pp, pm = L.path(d, g + h)[0], L.path(d, g - h)[0]
    assert np.allclose(dp, (np.array(pp) - np.array(pm)) / (2 * h), atol=1e-5)
    assert np.allclose(d2p, (np.array(pp) - 2 * np.array(p0) + np.array(pm)) / h ** 2, atol=1e-3)


def test_unknown_clock_refused():
    import pytest
    with pytest.raises(ValueError):
        WaveLeader(WaveParams(clock='sync'), dict(zip(['a'], line_slots(1, (0, 0), 90.0, 0.6))))


def _refs():
    from drona_controller.formation.wave_leader import Ref
    return {'a': Ref(0.54, 0.0, 0.9, 0.0, 0.1, 0.0, 0.0, 0.2, 0.0),
            'b': Ref(0.0, -0.54, 0.9, 0.1, 0.0, 0.0, 0.2, 0.0, 0.0)}


def test_separation_guard_is_off_at_normal_spacing():
    from drona_controller.formation.wave_leader import separation_guard
    refs = _refs()
    out, close = separation_guard(refs, {'a': (0.54, 0.0, 0.9), 'b': (0.0, -0.54, 0.9)}, 0.50)
    assert close == [] and out == refs
    out, close = separation_guard(refs, {'a': (0.42, -0.20, 0.9), 'b': (0.18, -0.32, 0.9)}, 0.0)
    assert close == [] and out == refs


def test_separation_guard_pushes_the_151605_pair_apart():
    from drona_controller.formation.wave_leader import separation_guard
    pa, pb = (0.42, -0.20, 0.9), (0.18, -0.32, 0.9)
    out, close = separation_guard(_refs(), {'a': pa, 'b': pb}, 0.50, push=1.0, max_shift=0.15)
    assert len(close) == 1 and close[0][2] == pytest.approx(0.268, abs=0.002)
    n = np.array([pa[0] - pb[0], pa[1] - pb[1]]) / close[0][2]
    da = np.array([out['a'].x - 0.54, out['a'].y - 0.0])
    db = np.array([out['b'].x - 0.0, out['b'].y + 0.54])
    assert da @ n == pytest.approx(0.116, abs=0.002) and db @ n == pytest.approx(-0.116, abs=0.002)
    for k, s in (('a', n), ('b', -n)):
        r = out[k]
        assert np.array([r.vx, r.vy]) @ s >= -1e-12 and np.array([r.ax, r.ay]) @ s >= -1e-12
        assert r.z == 0.9


def test_separation_guard_shift_is_capped_and_ignores_missing_estimates():
    from drona_controller.formation.wave_leader import separation_guard
    out, close = separation_guard(_refs(), {'a': (0.0, 0.05, 0.9), 'b': (0.0, -0.05, 0.9)}, 0.50, max_shift=0.15)
    assert out['a'].y - 0.0 == pytest.approx(0.15) and out['b'].y + 0.54 == pytest.approx(-0.15)
    out, close = separation_guard(_refs(), {'a': (0.0, 0.05, 0.9), 'b': None}, 0.50)
    assert close == [] and out == _refs()
