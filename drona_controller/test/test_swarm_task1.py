import importlib.util
import os

import pytest

from drona_controller.missions.swarm_guard_node import first_down

HERE = os.path.dirname(os.path.abspath(__file__))


def _launch():
    path = os.path.join(HERE, '..', 'launch', 'hw', 'hw_swarm_task1.launch.py')
    spec = importlib.util.spec_from_file_location('hw_swarm_task1', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_line_slots_centred_along_y():
    m = _launch()
    from numpy.testing import assert_allclose
    assert_allclose(m.line_slots(2, 0.0, 0.0, 1.0), [(0.0, -0.5), (0.0, 0.5)], atol=1e-12)
    assert_allclose(m.line_slots(3, 0.1, 0.2, 0.8), [(0.1, 0.2 - 0.8), (0.1, 0.2), (0.1, 0.2 + 0.8)], atol=1e-12)


def test_check_line_accepts_default_pair_and_trio():
    m = _launch()
    box = (2.13 / 2 - 0.3, 2.74 / 2 - 0.3)
    m.check_line(2, 0.0, 0.0, 1.0, 0.352, box)
    m.check_line(3, 0.0, 0.0, 1.0, 0.352, box)


def test_check_line_refuses_too_close_or_outside():
    m = _launch()
    box = (0.765, 1.07)
    with pytest.raises(RuntimeError, match='below the collision distance'):
        m.check_line(2, 0.0, 0.0, 0.3, 0.352, box)
    with pytest.raises(RuntimeError, match='outside the arena box'):
        m.check_line(4, 0.0, 0.0, 1.0, 0.352, box)
    with pytest.raises(RuntimeError, match='outside the arena box'):
        m.check_line(2, 0.9, 0.0, 1.0, 0.352, box)


def test_guard_ignores_drones_still_on_the_floor():
    assert first_down({'a': 'WAIT_LOCK', 'b': 'LANDED'}, flown=set()) is None


def test_guard_fires_on_a_flown_drone_landing():
    assert first_down({'a': 'HOLD', 'b': 'LAND'}, flown={'a', 'b'}) == 'b'
    assert first_down({'a': 'HOLD', 'b': 'LANDED'}, flown={'a', 'b'}) == 'b'


def test_guard_quiet_while_everyone_flies():
    assert first_down({'a': 'TAKEOFF', 'b': 'HOLD'}, flown={'a', 'b'}) is None


import numpy as np  # noqa: E402

from drona_controller.formation import vf_cbf as vc  # noqa: E402


def _assemble(starts, line_order, secs=60.0, rate=50.0, lag=0.3):
    vf = vc.VFConfig(formation='line', center=(0.0, 0.0), z0=0.9, line_dir=(0.0, 1.0), delta=1.0,
                     V_c=0.15, V_t=0.15, V_z=0.15, line_order=tuple(line_order))
    cbf = vc.CBFConfig(R_phys=0.116, margin=0.12, gamma=3.0, gamma_box=2.0, v_max=1.0, v_max_z=0.15,
                       box=(0.765, 1.07), z_max=1.4)
    dt = 1.0 / rate
    asm = vc.VFCBFAssembly(len(starts), vf, cbf, dt)
    P = np.array([[x, y, 0.0] for x, y in starts], float)
    carrot = vc.Carrot(P.copy(), dt, a_tau=0.15, reset_dist=0.5)
    sep = []
    for _ in range(int(secs * rate)):
        v = asm.step(P, None, P_field=carrot.p, dt=dt)
        pr, _, _ = carrot.step(v, P, dt=dt, can_reset=P[:, 2] > 0.1)
        P = P + (pr - P) * dt / lag
        sep.append(np.linalg.norm(P[0] - P[1]))
    return P, min(sep[int(2 * rate):]), asm


def test_fixed_line_slots_follow_line_order():
    vf = vc.VFConfig(formation='line', delta=1.0, line_order=(1, 0))
    assert vc.fixed_line_slots(2, vf).tolist() == [0.5, -0.5]
    with pytest.raises(ValueError):
        vc.fixed_line_slots(2, vc.VFConfig(formation='line', line_order=(0, 0)))


def test_default_keeps_the_order_along_the_line():
    P, _, _ = _assemble([(0.0, -0.3), (0.0, 0.3)], ())
    assert P[0, 1] < 0 < P[1, 1]


def test_swapped_slots_cross_and_keep_apart():
    P, closest, asm = _assemble([(0.0, -0.3), (0.0, 0.3)], (1, 0))
    assert P[0, 1] == pytest.approx(0.5, abs=0.06) and P[1, 1] == pytest.approx(-0.5, abs=0.06)
    assert P[:, 2] == pytest.approx(0.9, abs=0.05)
    assert closest > 0.352 - 0.03, closest
    assert asm.stats.infeasible == 0


def test_slot_order_arg_must_name_every_drone():
    m = _launch()
    assert m.slot_order('pluto_7 pluto_4', ['pluto_4', 'pluto_7']) == ['pluto_7', 'pluto_4']
    assert m.slot_order('', ['pluto_4', 'pluto_7']) == []
    with pytest.raises(RuntimeError):
        m.slot_order('pluto_7', ['pluto_4', 'pluto_7'])
    with pytest.raises(RuntimeError):
        m.slot_order('pluto_7 pluto_1', ['pluto_4', 'pluto_7'])


import math  # noqa: E402

BOX = (2.13 / 2 - 0.3, 2.74 / 2 - 0.3)


def test_diag_is_corner_to_corner():
    m = _launch()
    ang = m.line_angle('diag', BOX)
    assert ang == pytest.approx(math.degrees(math.atan2(1.07, 0.765)))
    assert m.line_angle('anti', BOX) == pytest.approx(-ang)
    assert m.line_angle('y', BOX) == 90.0 and m.line_angle('30', BOX) == 30.0
    with pytest.raises(RuntimeError):
        m.line_angle('sideways', BOX)


@pytest.mark.parametrize('n, want', [(2, 1.2), (3, 1.2), (4, 0.86)])
def test_auto_delta_spreads_as_far_as_the_box_allows(n, want):
    m = _launch()
    ang = m.line_angle('diag', BOX)
    d = m.line_delta('auto', n, 0.0, 0.0, ang, BOX)
    assert d == pytest.approx(want, abs=0.01)
    m.check_line(n, 0.0, 0.0, d, 0.352, BOX, ang)
    for x, y in m.line_slots(n, 0.0, 0.0, d, ang):
        assert abs(x) <= BOX[0] and abs(y) <= BOX[1]


def test_diag_gives_four_drones_more_room_than_along_y():
    m = _launch()
    along_y = m.max_delta(4, 0.0, 0.0, 90.0, BOX)
    diag = m.max_delta(4, 0.0, 0.0, m.line_angle('diag', BOX), BOX)
    assert along_y == pytest.approx(2 * 1.07 / 3) and diag == pytest.approx(2 * math.hypot(0.765, 1.07) / 3)
    with pytest.raises(RuntimeError, match='outside the arena box'):
        m.check_line(4, 0.0, 0.0, 0.85, 0.352, BOX, 90.0)
    m.check_line(4, 0.0, 0.0, 0.85, 0.352, BOX, m.line_angle('diag', BOX))


def test_diag_slots_match_the_wave_node():
    from drona_controller.formation.wave_leader import line_slots as wave_line_slots
    m = _launch()
    ang = m.line_angle('diag', BOX)
    np.testing.assert_allclose(m.line_slots(3, 0.1, -0.1, 0.9, ang), wave_line_slots(3, (0.1, -0.1), ang, 0.9),
                               atol=1e-12)


def test_camera_view_shrinks_the_box_at_the_top_of_the_wave():
    m = _launch()
    vx, vy = m.camera_view(3.33, 1.25, 720 / 1280)
    assert vx == pytest.approx(0.607, abs=0.005) and vy == pytest.approx(1.142, abs=0.01)
    box = (min(BOX[0], vx), min(BOX[1], vy))
    ang = m.line_angle('diag', box)
    d = m.line_delta('auto', 4, 0.0, 0.0, ang, box)
    for x, y in m.line_slots(4, 0.0, 0.0, d, ang):
        assert abs(x) <= vx and abs(y) <= vy


def test_throttle_floor_matches_the_descent_limit():
    m = _launch()
    from drona_controller.firmware import magis_model as mm
    fl = m.descent_floor(0.20)
    assert fl == pytest.approx(mm.climb_cms_to_throttle(-20.0) - 5)
    assert fl < 1275
    assert mm.climb_cms_to_throttle(-20.0) >= fl
    assert m.descent_floor(0.30) == m.THROTTLE_FLOOR
    assert m.descent_floor(0.20, '1275') == 1275.0


def test_named_line_directions():
    m = _launch()
    diag = math.degrees(math.atan2(BOX[1], BOX[0]))
    assert m.line_angle('horizontal', BOX) == 90.0 and m.line_angle('perpendicular', BOX) == 0.0
    assert m.line_angle('diagonal', BOX) == pytest.approx(diag)
    assert m.line_angle('anti_diagonal', BOX) == pytest.approx(-diag)
    assert m.line_angle('Anti-Diagonal', BOX) == pytest.approx(-diag)
    assert m.line_angle('y', BOX) == 90.0 and m.line_angle('diag', BOX) == pytest.approx(diag)
    with pytest.raises(RuntimeError, match='horizontal, perpendicular, diagonal'):
        m.line_angle('sideways', BOX)


def test_config_overrides_defaults(tmp_path):
    m = _launch()
    cfg = tmp_path / 'swarm.yaml'
    cfg.write_text('mission:\n  common: {wave_amplitude: 0.25, use_tof: true}\n  task1: {line_dir: horizontal, delta: 0.9}\n'
                   '  task2: {circle_radius: 0.6}\n')
    a = m.apply_config(m.ARGS, 'task1', str(cfg))
    assert a['line_dir'][0] == 'horizontal' and a['delta'][0] == '0.9'
    assert a['wave_amplitude'][0] == '0.25' and a['use_tof'][0] == 'true'
    assert a['line_dir'][1] == m.ARGS['line_dir'][1]
    assert m.ARGS['line_dir'][0] == 'diagonal'


def test_config_unknown_key_refused(tmp_path):
    m = _launch()
    cfg = tmp_path / 'swarm.yaml'
    cfg.write_text('mission: {task1: {line_angle: diagonal}}\n')
    with pytest.raises(RuntimeError, match='line_angle is not an argument'):
        m.apply_config(m.ARGS, 'task1', str(cfg))


def test_config_unknown_section_refused(tmp_path):
    m = _launch()
    cfg = tmp_path / 'swarm.yaml'
    cfg.write_text('stabiliser: {smc_xy_k: 0.5}\n')
    with pytest.raises(RuntimeError, match='unknown section'):
        m.node_sections(str(cfg))
    cfg.write_text('per_drone: {pluto_4: {wave: {rate: 10}}}\n')
    with pytest.raises(RuntimeError, match='per_drone.pluto_4'):
        m.node_sections(str(cfg))


def test_config_path_from_argv():
    m = _launch()
    assert m.config_path(['ros2', 'launch', 'x', 'config:=/tmp/a.yaml']) == '/tmp/a.yaml'
    assert m.config_path(['ros2', 'launch', 'x']) == m.CONFIG


def test_layer_order_and_clash():
    m = _launch()
    assert m.layer('f', 'wave', {'land': True, 'rate': 1}, {'land': False}, {'line_z': 0.9}) == \
        {'land': False, 'rate': 1, 'line_z': 0.9}
    with pytest.raises(RuntimeError, match='max_climb set by the launch'):
        m.layer('f', 'stabilizer', {}, {'max_climb': 0.3}, {'max_climb': 0.2})


def test_shipped_config_node_sections():
    m = _launch()
    secs, per = m.node_sections(m.CONFIG)
    assert secs['stabilizer']['smc_xy_k'] == 0.7 and secs['stabilizer']['smc_k_v'] == 2.0
    assert secs['vf_cbf_formation']['require_link'] is True and secs['wave']['land'] is True
    assert secs['estimator'] == {} and secs['bridge'] == {} and per == {}


def test_shipped_config_single_drone_sections():
    from drona_controller.tools import swarm_config
    for t in ('1', '2'):
        spec = importlib.util.spec_from_file_location(f's{t}', os.path.join(HERE, '..', 'launch', 'hw',
                                                                           f'hw_single_task{t}.launch.py'))
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        a = swarm_config.apply_config(mod.ARGS, (f'single_task{t}',))
        assert a['config'][0] == swarm_config.CONFIG
        def same(x, y):
            try:
                return float(x) == float(y)
            except ValueError:
                return x == y
        diff = {k: (a[k][0], v[0]) for k, v in mod.ARGS.items() if not same(a[k][0], v[0])}
        assert not diff, diff


def test_shipped_config_loads_for_both_tasks():
    m = _launch()
    a1 = m.apply_config(m.ARGS, 'task1')
    assert a1['line_dir'][0] == 'diagonal' and a1['delta'][0] == 'auto'
    assert (a1['line_z'][0], a1['wave_amplitude'][0], a1['wave_period'][0], a1['wave_cycles'][0]) == ('0.9', '0.3', '6.2', '3')
    spec = importlib.util.spec_from_file_location('t2', os.path.join(HERE, '..', 'launch', 'hw',
                                                                       'hw_swarm_task2.launch.py'))
    t2 = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(t2)
    a2 = t2.task1.apply_config(t2.ARGS, 'task2')
    assert a2['circle_radius'][0] == '0.42' and a2['ccw'][0] == 'true' and 'line_dir' not in a2
    assert (a2['line_z'][0], a2['wave_amplitude'][0], a2['wave_cycles'][0], a2['form_tol_xy'][0]) == \
        ('0.5', '0.1', '3', '0.15')


def test_stretched_wave_passes_its_own_check():
    from drona_controller.formation.wave_leader import WaveParams, line_slots, stretch_period, validate
    for amp in (0.10, 0.20, 0.22, 0.30):
        p = WaveParams(z0=1.0, amp=amp, period=2.0)
        p.period = stretch_period(p, 0.20)
        assert validate(p, dict(zip('ab', line_slots(2, (0, 0), 90.0, 0.74))), max_descent=0.20) == []


def test_wave_trough_refused_before_take_off():
    m = _launch()
    args = {'wave_period': '7.0', 'wave_cycles': '3', 'line_x': '0.0', 'line_y': '0.0'}
    shape = {'wave': {'line_dir': 90.0}, 'slots': [(0.0, -0.37), (0.0, 0.37)]}
    assert m.check_wave(args.get, shape, 2, 0.8, 0.2, 0.2) == pytest.approx(7.0)
    with pytest.raises(RuntimeError, match='lowest wave point'):
        m.check_wave(args.get, shape, 2, 0.5, 0.25, 0.2)
    assert m.check_wave(args.get, shape, 2, 0.5, 0.20, 0.2) > 0


def test_camera_view_from_the_calibration():
    import yaml
    m = _launch()
    calib = yaml.safe_load(open(os.path.join(os.path.dirname(__file__), '..', '..', 'cam_testing', 'arena_pnp.yaml')))
    if calib.get('created') != '2026-12-03 05:15:17':
        pytest.skip('arena_pnp.yaml recalibrated: values below are for the 2026-12-03 05:15 calibration')
    hx, hy = m.calib_view(calib, 1.0, (-1.35, -0.80))
    assert hx == pytest.approx(0.683 - 0.08, abs=0.005) and hy == pytest.approx(1.165 - 0.08, abs=0.005)
    assert hx < m.camera_view(calib['camera_position'][2], 1.0, 720 / 1280)[0]
