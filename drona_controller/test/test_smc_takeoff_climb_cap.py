import pytest
import rclpy

from drona_controller.firmware import magis_model as mm
from drona_controller.control.pluto_stabilizer import HOLD, TAKEOFF
from drona_controller.control.smc_stabilizer import SMCStabilizer
from test_smc_takeoff import HW_YAML, _start, _tick


def _node(*extra):
    rclpy.init(args=['--ros-args', '--params-file', HW_YAML, '-p', 'max_climb:=0.20', '-p', 'max_descent:=0.20',
                     '-p', 'throttle_min:=1148.0', '-p', 'target_z:=0.9', '-p', 'smc_z_notch_wn:=0.0',
                     *extra, '--log-level', 'fatal'])
    n = SMCStabilizer()
    n.sent = []
    n.publish_rc = lambda roll, pitch, yaw, thr, aux4, cmd=0: n.sent.append((roll, pitch, thr, aux4))
    return n


@pytest.fixture
def capped():
    n = _node('-p', 'takeoff_max_climb:=0.15')
    yield n
    n.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def uncapped():
    n = _node()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _airborne_far_below(n, z=0.3):
    _start(n, z=-0.05)
    for _ in range(15):
        _tick(n, z=0.05)
    n.set_mode(HOLD, '(test)')
    n.target_z, n.setpoint_z = 0.9, 0.9
    return _tick(n, z=z, vz=0.0)[2]


def test_takeoff_climb_is_capped_until_formation_height(capped):
    thr = _airborne_far_below(capped)
    assert thr == mm.climb_cms_to_throttle(15.0)
    assert capped.law.cfg.max_climb == pytest.approx(0.15)
    for z in (0.5, 0.7):
        assert _tick(capped, z=z)[2] <= mm.climb_cms_to_throttle(15.0)


def test_cap_released_at_formation_height_then_full_climb(capped):
    _airborne_far_below(capped)
    _tick(capped, z=0.9 - 0.10)
    assert capped.law.cfg.max_climb == pytest.approx(0.20)
    capped.target_z = capped.setpoint_z = 1.2
    assert _tick(capped, z=0.8)[2] == mm.climb_cms_to_throttle(20.0)


def test_cap_back_on_after_a_new_takeoff(capped):
    _airborne_far_below(capped)
    _tick(capped, z=0.85)
    assert capped.law.cfg.max_climb == pytest.approx(0.20)
    capped.set_mode(TAKEOFF, '(second flight)')
    assert capped._climb_capped


def test_descent_is_not_capped_and_floor_allows_full_descent(capped):
    _airborne_far_below(capped, z=0.88)
    capped.target_z = capped.setpoint_z = 0.80
    capped.ref_vel, capped.ref_acc, capped.ref_time = (0.0, 0.0, -0.20), (0.0, 0.0, 0.0), capped.now()
    thr = _tick(capped, z=0.88, vz=-0.15)[2]
    assert capped.mode == HOLD
    assert thr == mm.climb_cms_to_throttle(-20.0)
    assert thr < 1275


def test_off_by_default(uncapped):
    thr = _airborne_far_below(uncapped)
    assert thr == mm.climb_cms_to_throttle(20.0) and not uncapped._climb_capped
