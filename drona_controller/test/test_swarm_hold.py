import importlib.util
import os

import numpy as np
import pytest
import rclpy
import yaml

from drona_controller.missions.swarm_hold_node import SwarmHold

HERE = os.path.dirname(__file__)
LAUNCH = os.path.join(HERE, '..', 'launch', 'hw', 'hw_swarm_hold.launch.py')


def _launch():
    spec = importlib.util.spec_from_file_location('hw_swarm_hold', LAUNCH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _arg(tmp_path, **kw):
    f = tmp_path / 'drones.yaml'
    f.write_text(yaml.safe_dump({'drones': [
        {'name': 'pluto_4', 'ip': '10.0.0.4', 'rc_pitch_offset': -17},
        {'name': 'pluto_7', 'ip': '10.0.0.7', 'marker_id': 3},
        {'name': 'pluto_3', 'ip': '10.0.0.3'},
        {'name': 'pluto_8'}]}))
    vals = {'drones_file': str(f), 'marker_ids': '', 'targets': '', 'spacing': '0.8', 'min_separation': '0.6',
            'target_z': '0.5', **kw}
    return lambda k: vals.get(k, '')


def test_marker_ids_from_drones_yaml_then_name(tmp_path):
    m = _launch()
    d = m._drones(_arg(tmp_path, drones='pluto_4 pluto_7'))
    assert [(x['name'], x['marker_id']) for x in d] == [('pluto_4', 4), ('pluto_7', 3)]
    assert d[0]['offsets'] == {'rc_pitch_offset': -17.0}


def test_marker_ids_override_and_refusals(tmp_path):
    m = _launch()
    d = m._drones(_arg(tmp_path, drones='pluto_4,pluto_7', marker_ids='5 6'))
    assert [x['marker_id'] for x in d] == [5, 6]
    for bad in ({'drones': 'pluto_7 pluto_3'},
                {'drones': '4 7'},
                {'drones': 'pluto_4 pluto_4'},
                {'drones': 'pluto_4 pluto_8'},
                {'drones': 'pluto_4 pluto_7', 'marker_ids': '4'},
                {'drones': 'pluto_4', 'marker_ids': '9'}):
        with pytest.raises(RuntimeError):
            m._drones(_arg(tmp_path, **bad))


def test_hold_points(tmp_path):
    m = _launch()
    assert m._targets(_arg(tmp_path), 2) == [(0.0, -0.4, 0.5), (0.0, 0.4, 0.5)]
    assert m._targets(_arg(tmp_path, targets='0.3,0.5 -0.3,-0.5'), 2) == [(0.3, 0.5, 0.5), (-0.3, -0.5, 0.5)]
    for bad in ({'targets': '0,0.2 0,-0.2'},
                {'targets': '0,0.4'},
                {'targets': '1.2,0 0,0.4'}):
        with pytest.raises(RuntimeError):
            m._targets(_arg(tmp_path, **bad), 2)


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '-p', "drones:=['pluto_4','pluto_7']",
                     '-p', 'targets:=[0.0,-0.4,0.5,0.0,0.4,0.5]', '-p', 'hold_time:=5.0', '-p', 'lock_s:=2.0',
                     '--log-level', 'fatal'])
    n = SwarmHold()
    n.t = 0.0
    n.now = lambda: n.t
    n.refs, n.lands = {x: [] for x in n.names}, []
    for name in n.names:
        n.ref_pub[name].publish = lambda msg, name=name: n.refs[name].append(msg)
        n.land_pub[name].publish = lambda msg, name=name: n.lands.append(name)
    n.t_state = 0.0
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _ref(msg):
    t = msg.transforms[0].translation
    return t.x, t.y, t.z


def _locked(n, starts=None):
    starts = starts or {x: (n.targets[x][0] + 0.05, n.targets[x][1]) for x in n.names}
    for x in n.names:
        n.mode[x], n.vis[x] = 'WAIT_LOCK', True
        n.pos[x] = (starts[x][0], starts[x][1], 0.02)


def _fly(n, secs, lag=0.3, fn=None):
    dt = 1.0 / n.rate
    sep = []
    for _ in range(int(secs / dt)):
        n.t += dt
        for x in n.names:
            if n.refs[x] and n.mode[x] not in ('LAND', 'LANDED'):
                r = np.array(_ref(n.refs[x][-1]))
                p = np.array(n.pos[x]) + (r - np.array(n.pos[x])) * dt / lag
                n.pos[x] = tuple(p)
                if n.mode[x] in ('WAIT_LOCK', 'TAKEOFF'):
                    n.mode[x] = 'HOLD' if p[2] > 0.3 else 'TAKEOFF'
        if fn:
            fn(n)
        n.step()
        sep.append(n.min_separation())
    return sep


def test_common_takeoff_assemble_hold_land(node):
    n = node
    _locked(n)
    n.vis['pluto_7'] = False
    _fly(n, 5.0)
    assert n.state == 'WAIT_LOCK' and not any(n.refs.values())
    _locked(n)
    _fly(n, 2.2)
    assert n.state == 'ASSEMBLE' and all(n.refs.values())
    seen = []
    for _ in range(int(40.0 * n.rate)):
        _fly(n, 1.0 / n.rate)
        if not seen or seen[-1] != n.state:
            seen.append(n.state)
    assert seen[:3] == ['ASSEMBLE', 'HOLD', 'LAND'], seen
    assert set(n.lands) == {'pluto_4', 'pluto_7'}


@pytest.mark.parametrize('starts', [
    {'pluto_4': (-0.48, 0.36), 'pluto_7': (0.51, -0.71)},
    {'pluto_4': (0.0, 0.4), 'pluto_7': (0.0, -0.4)},
])
def test_any_start_reaches_the_points_and_keeps_apart(node, starts):
    n = node
    _locked(n, starts)
    sep = _fly(n, 60.0)
    assert n.state in ('HOLD', 'LAND', 'DONE'), n.state
    assert all(n.err(x) < 0.15 for x in n.names) or n.state != 'HOLD'
    d_s = n.cbf.d_s
    assert min(sep) > d_s - 0.03, (min(sep), d_s)


def test_one_drone_failsafe_lands_everyone(node):
    n = node
    _locked(n)
    _fly(n, 4.0)

    def one_lost(n):
        n.mode['pluto_7'] = 'LAND'
    _fly(n, 0.2, fn=one_lost)
    assert n.state == 'ABORT' and 'pluto_4' in n.lands


def test_takeoff_abort_on_the_floor_lands_the_other(node):
    n = node
    _locked(n)
    _fly(n, 2.3)

    def slid(n):
        n.mode['pluto_7'] = 'LANDED'
    _fly(n, 0.2, fn=slid)
    assert n.state == 'ABORT' and 'pluto_4' in n.lands


def test_no_common_lock_never_takes_off(node):
    n = node
    _locked(n)
    n.vis['pluto_7'] = False
    _fly(n, 61.0)
    assert n.state == 'DONE' and not any(n.refs.values())

class _Mk:
    def __init__(self, i):
        self.id = i


def test_router_gives_each_drone_only_its_own_single_marker():
    from drona_controller.estimation.marker_router import route
    ids = {4: 'pluto_4', 3: 'pluto_7'}
    out, dups, unknown = route([_Mk(4), _Mk(3), _Mk(0), _Mk(5)], ids)
    assert set(out) == {'pluto_4', 'pluto_7'} and out['pluto_4'].id == 4 and dups == 0 and unknown == 2
    out, dups, _ = route([_Mk(4), _Mk(4), _Mk(3)], ids)
    assert set(out) == {'pluto_7'} and dups == 1


def test_start_positions_and_marker_count(tmp_path):
    m = _launch()
    arg = _arg(tmp_path, drones='pluto_4 pluto_7')
    assert [x['start'] for x in m._drones(arg)] == [None, None]
    assert m._markers_in_file(arg) == 0
    assert m._markers_in_file(_arg(tmp_path, num_markers='3')) == 3


def test_safety_from_hardware_yaml(tmp_path):
    from drona_controller.tools import hw_params
    s, over = hw_params.vf_cbf()
    assert s['d_s'] == pytest.approx(0.352) and over == {}
    assert s['arena_margin'] == pytest.approx(0.30) and s['V_c'] == pytest.approx(0.15)
    s, over = hw_params.vf_cbf('', lambda k: {'form_tol_xy': '0.15', 'vf_speed': '0.12'}.get(k, ''))
    assert over == {'form_tol_xy': 0.15, 'V_c': 0.12, 'V_t': 0.12} and s['form_tol_xy'] == pytest.approx(0.15)
    hw = tmp_path / 'hw.yaml'
    hw.write_text(yaml.safe_dump({'/**/vf_cbf_formation': {'ros__parameters': {
        **{k: 1.0 for k in hw_params.REQUIRED}, 'drone_diagonal': 0.4, 'cbf_margin': 0.3}}}))
    m = _launch()
    with pytest.raises(RuntimeError):
        m._targets(_arg(tmp_path, min_separation='0.6', params=str(hw)), 2)

def test_holds_at_the_absolute_height(node):
    n = node
    _locked(n)
    for x in n.names:
        n.pos[x] = (n.pos[x][0], n.pos[x][1], -0.09)
    _fly(n, 25.0)
    assert all(abs(_ref(n.refs[x][-1])[2] - 0.5) < 0.02 for x in n.names)
