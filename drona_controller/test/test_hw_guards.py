import json
import os

import pytest
import rclpy

from drona_controller.control.pluto_stabilizer import HOLD, LAND, LANDED, TAKEOFF, PlutoOuterLoopPID

HERE = os.path.dirname(__file__)
HOLD_YAML = os.path.join(HERE, '..', 'config', 'hardware_hold.yaml')
LOGS = json.load(open(os.path.join(HERE, 'data', 'takeoffs_2026-11-27.json')))


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '--params-file', HOLD_YAML, '-p', 'target_z:=0.5', '--log-level', 'fatal'])
    n = PlutoOuterLoopPID()
    n.sent = []
    n.publish_rc = lambda roll, pitch, yaw, thr, aux4, cmd=0: n.sent.append((roll, pitch, thr, aux4))
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _start(n, z=-0.05, x=0.0, y=-0.3):
    now = n.now()
    n.curr_x, n.curr_y, n.curr_z, n.vx, n.vy, n.vz, n.yaw = x, y, z, 0.0, 0.0, 0.0, 0.0
    n.vision_ok, n.vision_ok_since, n.vision_lost_since = True, now - 10.0, None
    n.last_state_estimate_time = now
    n.set_mode(TAKEOFF, '(test)')
    n.mode_start = now - n.arm_time - 0.01


def _tick(n, z=None, x=None, y=None, vz=None, dt_back=0.0):
    for k, v in (('curr_z', z), ('curr_x', x), ('curr_y', y), ('vz', vz)):
        if v is not None:
            setattr(n, k, v)
    n.last_state_estimate_time = n.now()
    if dt_back:
        n.climb_start -= dt_back
    n.control_loop()
    return n.sent[-1]


def _lifted(n):
    _start(n)
    for _ in range(12):
        _tick(n, z=0.02)


def test_hold_settings_loaded(node):
    assert node.arm_time == 1.0 and node.int_lim_xy == 5.0
    assert node.takeoff_abort_s == 4.0 and node.takeoff_abort_slide == 0.15
    assert node.runaway_vz == 0.8 and node.runaway_vz_s == 0.4 and node.runaway_vz_hard == 1.4
    assert node.runaway_above == 0.30


def test_arm_step_then_climb(node):
    _start(node)
    node.mode_start = node.now()
    _, _, thr, aux4 = _tick(node)
    assert (thr, aux4) == (1000, 1500) and node.climb_start is None
    node.mode_start = node.now() - node.arm_time - 0.01
    _, _, thr, _ = _tick(node)
    assert thr > 1500 and node.climb_start is not None


def test_abort_when_it_does_not_lift(node):
    _start(node)
    _tick(node, z=-0.05)
    _, _, thr, aux4 = _tick(node, z=-0.04, dt_back=4.1)
    assert node.mode == LANDED and (thr, aux4) == (1000, 1000)


def test_abort_when_it_slides_on_the_floor(node):
    _start(node, x=0.0, y=-0.30)
    _tick(node)
    _tick(node, x=0.08, y=-0.38)
    assert node.mode == TAKEOFF
    _, _, thr, aux4 = _tick(node, x=0.12, y=-0.42)
    assert node.mode == LANDED and (thr, aux4) == (1000, 1000)


def test_sustained_fast_climb_lands(node):
    _lifted(node)
    for _ in range(int(0.3 / node.dt)):
        _tick(node, z=0.2, vz=1.1)
    assert node.mode in (TAKEOFF, HOLD)
    for _ in range(int(0.12 / node.dt)):
        _tick(node, z=0.3, vz=1.1)
    assert node.mode == LAND


def test_single_vz_spike_does_not_land(node):
    _lifted(node)
    for vz in (0.3, 1.5, 0.3, 1.5, 1.5, 0.2, 0.9, 0.9, 0.1):
        _tick(node, z=0.2, vz=vz)
    assert node.mode in (TAKEOFF, HOLD)


def _replay(node, rows):
    _start(node, z=rows[0][4], x=rows[0][2], y=rows[0][3])
    t_prev = rows[0][0]
    for t, mode, x, y, z, vx, vy, vz, vis in rows:
        node.vision_ok = bool(vis)
        node.climb_start = node.now() - (t - rows[0][0])
        for _ in range(max(1, round((t - t_prev) / node.dt))):
            _tick(node, x=x, y=y, z=z, vz=vz)
        t_prev = t
        if node.mode in (LAND, LANDED):
            return t, z
    return None, None


@pytest.mark.parametrize('flight', ['pid_d1', 'pid_d4_burst'])
def test_replay_good_hovers_are_not_interrupted(node, flight):
    t, _ = _replay(node, LOGS[flight])
    assert t is None and node.mode in (TAKEOFF, HOLD)


def test_replay_runaway_lands_early(node):
    t, z = _replay(node, LOGS['runaway_d1'])
    assert t is not None and z < 0.45


def test_takeoff_stick_reaches_full_climb_on_the_floor(node):
    _start(node, z=-0.05)
    for _ in range(80):
        _, _, thr, aux4 = _tick(node, z=-0.05)
    assert node.mode == TAKEOFF and aux4 == 1500
    assert thr == node.throttle_max == 1825.0


def test_trim_offsets_only_after_liftoff_ramped(node):
    import math
    assert (node.rc_roll_offset, node.rc_pitch_offset) == (0.0, 0.0)
    node.rc_roll_offset, node.rc_pitch_offset = -4.0, -16.0
    _start(node, z=0.02, x=0.0, y=0.0)
    node.yaw = 0.0
    roll, pitch, _, _ = _tick(node, z=0.02)
    assert (roll, pitch) == (1500, 1500)
    _tick(node, z=0.3)
    node.liftoff_time -= 1.0
    roll, pitch, _, _ = _tick(node, z=0.3)
    assert math.isclose(roll, 1500 + node.rc_roll_offset, abs_tol=1)
    assert math.isclose(pitch, 1500 + node.rc_pitch_offset, abs_tol=1)


def test_yaw_deadband_slew_and_takeoff_heading(node):
    import math
    _start(node)
    node.yaw = 0.4
    node.set_mode(HOLD, '(test)')
    node.set_mode(TAKEOFF, '(test)')
    assert node.target_yaw == 0.4
    node.yaw = 0.4 + math.radians(2.0)
    assert node.yaw_stick(node.max_yaw_rc) == 1500.0
    node.yaw = 0.4 - math.radians(30.0)
    first = node.yaw_stick(node.max_yaw_rc)
    assert math.isclose(first, 1500.0 - node.yaw_slew * node.dt)
    for _ in range(100):
        last = node.yaw_stick(node.max_yaw_rc)
    assert math.isclose(last, 1500.0 - node.kp_yaw * math.radians(27.0), abs_tol=0.5)
    assert last >= 1500 - node.max_yaw_rc
