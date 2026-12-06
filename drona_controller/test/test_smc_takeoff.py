import json
import os

import pytest
import rclpy

from drona_controller.firmware import magis_model as mm
from drona_controller.control.pluto_stabilizer import HOLD, LAND, LANDED, TAKEOFF
from drona_controller.control.smc_stabilizer import SMCStabilizer

HERE = os.path.dirname(__file__)
HW_YAML = os.path.join(HERE, '..', 'config', 'hardware.yaml')
LOGS = json.load(open(os.path.join(HERE, 'data', 'takeoffs_2026-11-27.json')))


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '--params-file', HW_YAML, '-p', 'max_climb:=0.15', '-p', 'max_descent:=0.15',
                     '-p', 'target_z:=0.5', '-p', 'smc_z_notch_wn:=0.0', '--log-level', 'fatal'])
    n = SMCStabilizer()
    n.sent = []
    n.publish_rc = lambda roll, pitch, yaw, thr, aux4, cmd=0: n.sent.append((roll, pitch, thr, aux4))
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _start(n, z=-0.07, x=0.0, y=-0.3):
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


def test_hardware_values_loaded(node):
    assert node.liftoff_climb == pytest.approx(0.13)
    assert node.takeoff_abort_s == 4.0 and node.takeoff_abort_slide == 0.15
    assert node.liftoff_ramp == pytest.approx(0.10) and node.liftoff_climb_max == pytest.approx(0.25)
    assert node.runaway_vz == 0.8 and node.runaway_vz_s == 0.4 and node.runaway_vz_hard == 1.4
    assert node.runaway_above == 0.30


def test_gentle_fixed_liftoff_request_then_smc(node):
    _start(node)
    roll, pitch, thr, aux4 = _tick(node)
    assert thr == mm.climb_cms_to_throttle(13.0) and thr <= 1712
    assert (roll, pitch, aux4) == (1500, 1500, 1500)
    for _ in range(5):
        assert _tick(node)[2] == thr
    for _ in range(12):
        _tick(node, z=-0.07 + 0.065)
    assert node.lifted and node.mode in (TAKEOFF, HOLD)


def test_abort_when_it_does_not_lift(node):
    _start(node)
    _tick(node, z=-0.06)
    roll, pitch, thr, aux4 = _tick(node, z=-0.05, dt_back=4.1)
    assert node.mode == LANDED and (thr, aux4) == (1000, 1000)


def test_abort_when_it_slides_on_the_floor(node):
    _start(node, x=0.0, y=-0.30)
    _tick(node)
    _tick(node, x=0.08, y=-0.38)
    assert node.mode == TAKEOFF
    _, _, thr, aux4 = _tick(node, x=0.12, y=-0.42)
    assert node.mode == LANDED and (thr, aux4) == (1000, 1000)


def _lifted(node):
    _start(node)
    for _ in range(12):
        _tick(node, z=0.05)


def test_sustained_fast_climb_lands(node):
    _lifted(node)
    for _ in range(int(0.3 / node.dt)):
        _tick(node, z=0.2, vz=1.1)
    assert node.mode in (TAKEOFF, HOLD)
    for _ in range(int(0.12 / node.dt)):
        _tick(node, z=0.3, vz=1.1)
    assert node.mode == LAND


def test_very_fast_climb_lands_at_once(node):
    _lifted(node)
    _tick(node, z=0.2, vz=1.5)
    _tick(node, z=0.25, vz=1.6)
    assert node.mode != LAND
    _tick(node, z=0.3, vz=1.7)
    assert node.mode == LAND


def test_single_vz_spike_does_not_land(node):
    _lifted(node)
    for vz in (0.3, 1.5, 0.3, 1.5, 1.5, 0.2, 0.9, 0.9, 0.1):
        _tick(node, z=0.2, vz=vz)
    assert node.mode in (TAKEOFF, HOLD)


def test_overshoot_above_reference_lands(node):
    _lifted(node)
    node.mode = HOLD
    _tick(node, z=0.70, vz=0.1)
    assert node.mode == HOLD
    _tick(node, z=0.83, vz=0.1)
    assert node.mode == LAND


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


def test_replay_drone1_runaway_lands_early(node):
    t, z = _replay(node, LOGS['runaway_d1'])
    assert t is not None and z < 0.45


@pytest.mark.parametrize('flight', ['pid_d1', 'pid_d4_burst'])
def test_replay_good_pid_takeoff_is_not_interrupted(node, flight):
    t, _ = _replay(node, LOGS[flight])
    assert t is None and node.mode in (TAKEOFF, HOLD)


def test_liftoff_request_ramps_to_full_stick_on_the_floor(node):
    _start(node)
    first = _tick(node)[2]
    assert first == mm.climb_cms_to_throttle(13.0)
    mid = _tick(node, dt_back=0.6)[2]
    assert first < mid < node.throttle_max
    top = _tick(node, dt_back=1.0)[2]
    assert top == node.throttle_max == 1825.0
    assert node.mode == TAKEOFF


def test_liftoff_request_freezes_once_rising(node):
    _start(node)
    _tick(node)
    _tick(node, dt_back=0.5)
    held = _tick(node, z=-0.07 + node.liftoff_height)[2]
    assert _tick(node, z=-0.07 + node.liftoff_height, dt_back=1.0)[2] == held


def test_a_few_cm_up_without_a_climb_keeps_ramping(node):
    assert node.liftoff_vz_detect > 0.0
    _start(node)
    _tick(node)
    a = _tick(node, z=-0.07 + 0.035, vz=0.07, dt_back=0.4)[2]
    b = _tick(node, z=-0.07 + 0.035, vz=0.07, dt_back=0.3)[2]
    assert b > a and not node._rising


def test_smc_stick_trim_after_liftoff_and_yaw_hold(node):
    import math
    node.rc_roll_offset, node.rc_pitch_offset = -4.0, -16.0
    _start(node, x=0.0, y=0.0)
    node.target_x = node.target_y = 0.0
    roll, pitch, _, _ = _tick(node)
    assert (roll, pitch) == (1500, 1500)
    assert node.hold_takeoff_yaw and node.yaw_deadband == pytest.approx(math.radians(3.0))
    assert (node.kp_yaw, node.max_yaw_rc, node.yaw_slew) == (100.0, 60.0, 100.0)
    node.lifted = True
    _tick(node, z=0.3)
    node.liftoff_time -= 1.0
    roll, pitch, _, _ = _tick(node, z=0.3)
    assert roll - 1500 == pytest.approx(-4.0, abs=3) and pitch - 1500 == pytest.approx(-16.0, abs=3)


def test_trim_start_values_loaded(node):
    assert node.trim_start_up == pytest.approx(0.03) and node.trim_ramp_s == pytest.approx(0.3)


def test_trim_starts_at_the_detected_climb_not_at_10_cm(node):
    node.rc_roll_offset, node.rc_pitch_offset = 20.0, -20.0
    _start(node, x=0.0, y=0.0)
    node.target_x = node.target_y = 0.0
    assert _tick(node)[:2] == (1500, 1500)
    _tick(node, z=-0.07 + 0.04, vz=0.2)
    assert node._rising and node.liftoff_time is not None
    node.liftoff_time -= node.trim_ramp_s
    roll, pitch = _tick(node, z=-0.07 + 0.05, vz=0.2)[:2]
    assert node.height_up() < 0.10
    assert roll - 1500 == pytest.approx(20.0, abs=3) and pitch - 1500 == pytest.approx(-20.0, abs=3)


def test_floor_vz_noise_alone_does_not_start_the_trim(node):
    node.rc_roll_offset = 20.0
    _start(node, x=0.0, y=0.0)
    node.target_x = node.target_y = 0.0
    _tick(node)
    roll = _tick(node, z=-0.07 + 0.01, vz=0.3)[0]
    assert node.liftoff_time is None and roll == 1500


def test_gradual_liftoff_values_loaded(node):
    assert node.liftoff_vz_detect == 0.15 and node.liftoff_backoff == 0.04


def test_rising_by_vz_backs_off_before_the_height_moves(node):
    node.liftoff_backoff = 0.04
    """052751 pluto_2: vz +0.32 m/s while the height still read +1 cm; the ramp went on to 1738."""
    node.liftoff_vz_detect = 0.15
    _start(node)
    _tick(node)
    peak = _tick(node, dt_back=0.3)[2]
    backed = _tick(node, z=-0.07 + 0.01, vz=0.32)[2]
    assert backed < peak
    assert backed == mm.climb_cms_to_throttle(100 * max(node.liftoff_climb, node._liftoff_req - 0.04))
    assert _tick(node, z=-0.07 + 0.02, vz=0.30, dt_back=1.0)[2] == backed


def test_backoff_never_below_base_climb(node):
    node.liftoff_backoff = 0.04
    node.liftoff_vz_detect = 0.15
    _start(node)
    first = _tick(node)[2]
    assert _tick(node, z=-0.07 + 0.01, vz=0.4)[2] == first


def test_floor_vz_noise_does_not_trigger(node):
    node.liftoff_vz_detect = 0.15
    _start(node)
    _tick(node)
    a = _tick(node, vz=0.09, dt_back=0.3)[2]
    b = _tick(node, vz=0.09, dt_back=0.3)[2]
    assert b > a and not node._rising


def test_sinking_back_resumes_the_ramp_from_the_held_value(node):
    node.liftoff_backoff = 0.04
    node.liftoff_vz_detect = 0.15
    _start(node)
    _tick(node)
    _tick(node, dt_back=0.6)
    held = node._liftoff_req
    _tick(node, z=-0.07 + 0.01, vz=0.3)
    _tick(node, z=-0.07, vz=0.0)
    node._sunk_since -= 0.31
    resumed = _tick(node, z=-0.07, vz=0.0)[2]
    assert not node._rising
    assert resumed == mm.climb_cms_to_throttle(100 * held)
    assert _tick(node, z=-0.07, vz=0.0, dt_back=0.3)[2] > resumed


def _fly_planner(n):
    n.ref_time = n.now()


@pytest.mark.parametrize('floor', [-0.13, 0.0, 0.164])
def test_planner_takeoff_stays_in_takeoff_on_a_high_floor_reading(node, floor):
    _start(node, z=floor)
    _fly_planner(node)
    _tick(node, z=floor)
    for _ in range(5):
        _fly_planner(node)
        _tick(node, z=floor, dt_back=0.2)
    assert node.mode == TAKEOFF and not node.lifted
    _fly_planner(node)
    _tick(node, z=floor + 0.16, vz=0.3)
    assert node.mode == HOLD


def test_trim_and_integrator_wait_for_the_drone_to_leave_a_high_floor(node):
    node.rc_roll_offset = 20.0
    _start(node, z=0.164)
    _fly_planner(node)
    _tick(node, z=0.164)
    _fly_planner(node)
    roll = _tick(node, z=0.164, dt_back=0.5)[0]
    assert node.liftoff_time is None and abs(roll - 1500) < 20
    assert node.height_up() == pytest.approx(0.0)


def _traj(n, z, vz=0.15):
    from geometry_msgs.msg import Transform, Twist
    from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint
    m = MultiDOFJointTrajectoryPoint()
    t = Transform()
    t.translation.x, t.translation.y, t.translation.z = n.curr_x, n.curr_y, z
    v = Twist()
    v.linear.z = vz
    m.transforms, m.velocities = [t], [v]
    n.trajectory_ref_cb(m)


def test_planner_lift_reference_is_not_raised_to_20_cm(node):
    _start(node)
    _traj(node, 0.08)
    assert node.target_z == pytest.approx(0.08)
    _traj(node, -0.20)
    assert node.target_z == pytest.approx(node.ground_z)


def test_above_the_planner_after_liftoff_the_climb_request_drops(node):
    _start(node)
    node.lifted = True
    node.set_mode(HOLD, '(test)')
    node.curr_z, node.vz = 0.18, 0.35
    _traj(node, 0.11)
    thr = _tick(node)[2]
    assert thr < mm.climb_cms_to_throttle(100 * node.law.cfg.max_climb) - 5


def test_plain_setpoint_keeps_20_cm_above_the_take_off_point(node):
    _start(node)
    node._set_target(0.0, 0.0, 0.05)
    assert node.target_z == pytest.approx(node.ground_z + 0.2)
