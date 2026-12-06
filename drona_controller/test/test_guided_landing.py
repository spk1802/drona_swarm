import os
from collections import deque

import pytest
import rclpy

from drona_controller.firmware import magis_model as mm
from drona_controller.control.pluto_stabilizer import HOLD, LAND, LANDED
from drona_controller.control.smc_stabilizer import SMCStabilizer

HW_YAML = os.path.join(os.path.dirname(__file__), '..', 'config', 'hardware.yaml')
GROUND = -0.04


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '--params-file', HW_YAML, '-p', 'max_climb:=0.15', '-p', 'max_descent:=0.15',
                     '-p', 'target_z:=0.9', '-p', 'smc_z_notch_wn:=0.0', '--log-level', 'fatal'])
    n = SMCStabilizer()
    n.sent = []
    n.publish_rc = lambda roll, pitch, yaw, thr, aux4, cmd=0: n.sent.append((roll, pitch, thr, aux4, cmd))
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _hover(n, z=0.95, x=0.0, y=0.07):
    now = n.now()
    n.curr_x, n.curr_y, n.curr_z, n.vx, n.vy, n.vz, n.yaw = x, y, z, 0.0, 0.0, 0.0, 0.0
    n.vision_ok, n.vision_ok_since, n.vision_lost_since = True, now - 10.0, None
    n.last_state_estimate_time = now
    n.ground_z, n.ground_xy = GROUND, (x, y)
    n.target_x, n.target_y, n.target_z = 0.0, 0.0, 0.9
    n.mode = HOLD
    n.land_cb(None)
    assert n.mode == LAND


def _fly_landing(n, gain=1.0, delay=0.35, T=20.0, on_tick=None, floor=GROUND):
    queue = deque([0.0] * int(round(delay / n.dt)))
    t, touch_vz, vmax, t0 = 0.0, None, 0.0, n.mode_start
    while t < T:
        n.mode_start = t0 - t
        n.last_state_estimate_time = n.now()
        if on_tick:
            on_tick(n, t)
        n.control_loop()
        if n.mode == LANDED:
            return t, touch_vz, vmax
        thr = n.sent[-1][2]
        queue.append(gain * mm.throttle_to_climb_cms(thr) / 100.0)
        vz = queue.popleft()
        z = n.curr_z + vz * n.dt
        if z <= floor:
            if touch_vz is None:
                touch_vz = vz
            z, vz = floor, 0.0
        n.curr_z, n.vz = z, vz
        vmax = max(vmax, abs(vz))
        t += n.dt
    return None, touch_vz, vmax


def test_hardware_values_loaded(node):
    assert node.land_guided is True
    assert node.land_speed == pytest.approx(0.15) and node.land_slow_speed == pytest.approx(0.08)


@pytest.mark.parametrize('floor_up', [0.0, 0.07])
@pytest.mark.parametrize('gain,delay', [(0.9, 0.25), (0.9, 0.45), (2.0, 0.25), (2.0, 0.45)])
def test_guided_landing_is_soft_and_disarms_on_the_floor(node, gain, delay, floor_up):
    _hover(node)
    floor = GROUND + floor_up
    t, touch_vz, vmax = _fly_landing(node, gain, delay, floor=floor)
    assert node.mode == LANDED
    assert t is not None and t < 14.0
    if touch_vz is not None:
        assert abs(touch_vz) <= 0.12
    else:
        assert node.curr_z - floor <= 0.03 and abs(node.vz) <= 0.06
    assert vmax <= 0.15 * gain + 0.01
    assert not any(c == 2 for *_, c in node.sent)
    assert node.sent[-1][3] == 1000


@pytest.mark.parametrize('floor_up', [-0.12, 0.0, 0.07])
def test_stays_pressed_down_near_the_floor(node, floor_up):
    _hover(node)
    floor = GROUND + floor_up
    thr = []

    def watch(n, t):
        if n._land_at_floor and n.sent and n.sent[-1][3] == 1500:
            thr.append(n.sent[-1][2])
    seen, contact = _floor_contact_watch(floor)

    def both(n, t):
        watch(n, t)
        contact(n, t)
    t, _, _ = _fly_landing(node, 0.9, 0.35, floor=floor, on_tick=both)
    assert node.mode == LANDED and thr
    assert max(thr) <= mm.climb_cms_to_throttle(-7.0)
    assert t - seen['t_floor'] < 1.2
    assert not any(c == 2 for *_, c in node.sent)


def test_stopped_above_the_floor_hands_over_to_firmware_land(node):
    _hover(node)
    _fly_landing(node, floor=GROUND + 0.20, T=25.0)
    assert node.mode == LAND and node._land_fallback
    assert any(c == 2 for *_, c in node.sent) and all(a == 1500 for *_, a, _c in node.sent)


def test_no_tilt_near_the_floor(node):
    _hover(node)
    tilts = []

    def watch(n, t):
        if n.curr_z < GROUND + 0.09 and n.sent:
            tilts.append(n.sent[-1][:2])
    node.curr_x = 0.2
    _fly_landing(node, on_tick=watch)
    assert tilts and all(r == 1500 and p == 1500 for r, p in tilts[1:])


def test_false_low_marker_mid_air_does_not_disarm(node):
    _hover(node)

    def glitch(n, t):
        if 1.0 <= t < 1.6:
            n.curr_z, n.vz = -1.20, 0.0
    _fly_landing(node, T=1.8, on_tick=glitch)
    assert node.mode == LAND


def test_lost_camera_falls_back_to_firmware_land(node):
    _hover(node)

    def lose(n, t):
        if t >= 1.0:
            n.vision_ok = False
    _fly_landing(node, T=1.5, on_tick=lose)
    assert node.mode == LAND
    assert node.sent[-1][4] in (0, 2) and any(c == 2 for *_, c in node.sent)
    assert node._land_fallback


def test_landing_keeps_position_on_the_landing_point(node):
    _hover(node, x=0.0, y=0.07)
    assert node._land_xy == (0.0, 0.0)
    _hover(node, x=0.6, y=0.0)
    assert node._land_xy == (0.6, 0.0)


def _floor_contact_watch(floor):
    seen = {}

    def watch(n, t):
        if 't_floor' not in seen and n.curr_z <= floor + 0.01:
            seen['t_floor'] = t
    return seen, watch


@pytest.mark.parametrize('gain,delay', [(0.9, 0.25), (1.05, 0.38), (2.0, 0.45)])
def test_disarms_soon_after_reaching_the_floor(node, gain, delay):
    _hover(node)
    seen, watch = _floor_contact_watch(GROUND)
    t, _, _ = _fly_landing(node, gain, delay, on_tick=watch)
    assert node.mode == LANDED and 't_floor' in seen
    assert t - seen['t_floor'] < 1.2


def test_sliding_on_the_floor_disarms(node):
    _hover(node)
    rng = __import__('random').Random(0)
    seen, watch = _floor_contact_watch(GROUND)

    def slide(n, t):
        watch(n, t)
        if n.curr_z <= GROUND + 0.01:
            n.vx, n.vy = 0.35, 0.2
            n.vz = rng.choice([-0.12, 0.10, -0.09, 0.14])
    _fly_landing(node, 1.0, 0.3, on_tick=slide)
    assert node.mode == LANDED
    assert node.sent and node.sent[-1][3] == 1000


def test_camera_lost_on_the_floor_disarms_instead_of_firmware_land(node):
    _hover(node)

    def lose_on_floor(n, t):
        if n._land_ref_low and n.curr_z <= GROUND + 0.02:
            n.vision_ok = False
            n.vz = 0.2
    _fly_landing(node, 1.0, 0.3, on_tick=lose_on_floor)
    assert node.mode == LANDED
    assert not any(c == 2 for *_, c in node.sent)


def test_bounce_after_the_reference_is_down_keeps_level_sticks(node):
    _hover(node)
    tilts = []
    node.curr_x = 0.2

    def hop(n, t):
        if n._land_touched:
            n.curr_z = max(n.curr_z, GROUND + 0.14)
            n.vz = 0.3
            if n.sent:
                tilts.append(n.sent[-1][:2])
    _fly_landing(node, 1.0, 0.3, on_tick=hop, T=12.0)
    assert tilts and all(r == 1500 and p == 1500 for r, p in tilts[1:])


def test_keeps_position_hold_until_it_is_down(node):
    _hover(node)
    tilts = []
    node.curr_x = 0.2

    def watch(n, t):
        if n._land_ref_low and not n._land_touched and n.curr_z > GROUND + 0.12 and n.sent:
            tilts.append(n.sent[-1][:2])
    _fly_landing(node, 0.9, 0.38, on_tick=watch)
    assert tilts and any(p != 1500 or r != 1500 for r, p in tilts)


def test_floor_slide_values_loaded(node):
    assert node.land_skid_speed == pytest.approx(0.08) and node.land_touch_max_s == pytest.approx(0.5)


def test_no_stick_trim_once_down(node):
    node.rc_roll_offset, node.rc_pitch_offset = 20.0, -20.0
    node.liftoff_time = node.now() - 5.0
    _hover(node)
    assert node.trim_offsets(node.now()) == (20.0, -20.0)
    down = []

    def watch(n, t):
        if n._land_touched and n.sent and n.sent[-1][3] == 1500:
            down.append(n.sent[-1][:2])
    _fly_landing(node, 1.0, 0.3, on_tick=watch)
    assert node.mode == LANDED
    assert down[1:] and all(r == 1500 and p == 1500 for r, p in down[1:])


def test_slow_floor_slide_disarms_quickly(node):
    _hover(node)
    seen = {}

    def slide(n, t):
        if n._land_touched:
            seen.setdefault('t', t)
            n.vx, n.vz = 0.06, (0.05 if int(t / n.dt) % 2 else -0.05)
    t, _, _ = _fly_landing(node, 1.0, 0.3, on_tick=slide)
    assert node.mode == LANDED and t - seen['t'] <= 0.8


def test_bounce_out_of_the_band_does_not_disarm_in_the_air(node):
    _hover(node)
    armed_above = []

    def hop(n, t):
        if n._land_touched:
            n.curr_z, n.vz = GROUND + 0.20, 0.0
            armed_above.append(n.sent[-1][3] if n.sent else 1500)
    _fly_landing(node, 1.0, 0.3, on_tick=hop, T=3.0)
    assert node.mode == LAND and node.sent[-1][3] == 1500
