import struct
import time

import pytest

from fake_pluto import FakePluto, closed_port
from pluto_swarm_bridge.pluto_msp import CMD_LAND, PlutoLink

RATE = 25.0


def wait_for(cond, timeout=3.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return True
        time.sleep(0.02)
    return False


@pytest.fixture
def two_fakes():
    a, b = FakePluto(), FakePluto(roll=5.0)
    yield a, b
    a.close()
    b.close()


def make(name, port, trims=(0, 0), **kw):
    return PlutoLink(name, "127.0.0.1", port, key_file="", rate_hz=RATE, rc_timeout=0.5, trims=trims,
                     log=lambda m: None, **kw)


def test_rc_rate_and_trims_on_both(two_fakes):
    a, b = two_fakes
    la, lb = make("a", a.port, trims=(4, 6)), make("b", b.port, trims=(-3, 2))
    la.start()
    lb.start()
    try:
        assert wait_for(lambda: la.connected and lb.connected)
        t0 = time.monotonic()
        time.sleep(2.0)
        for f in (a, b):
            n = len(f.rc_frames_since(t0)) / 2.0
            assert RATE * 0.8 <= n <= RATE * 1.2, f"{n:.1f} RC frames/s"
        assert [t for _, t in a.trims] == [(4, 6)]
        assert [t for _, t in b.trims] == [(-3, 2)]
        assert a.rc_frames_since(0)[-1] == [1500, 1500, 1000, 1500, 1000, 1000, 1500, 1000]
        assert wait_for(lambda: la.get_telemetry()[0].get("roll_deg") == -12.5)
        assert wait_for(lambda: lb.get_telemetry()[0].get("roll_deg") == 5.0)
    finally:
        la.stop(land=False)
        lb.stop(land=False)


def test_stale_rc_while_armed_lands_once(two_fakes):
    a, _ = two_fakes
    la = make("a", a.port)
    la.start()
    try:
        assert wait_for(lambda: la.connected)
        la.set_rc(roll=1500, pitch=1500, yaw=1500, throttle=1500, aux4=1500)
        t0 = time.monotonic()
        time.sleep(0.6 + 0.1)
        assert a.commands_since(t0) == [CMD_LAND]
        la.set_rc(aux4=1000)
        t1 = time.monotonic()
        time.sleep(1.0)
        assert a.commands_since(t1) == []
    finally:
        la.stop(land=False)


def test_stop_sends_land(two_fakes):
    a, _ = two_fakes
    la = make("a", a.port)
    la.start()
    assert wait_for(lambda: la.connected)
    t0 = time.monotonic()
    la.stop(land=True)
    assert wait_for(lambda: a.commands_since(t0) == [CMD_LAND], 1.0)
    assert not la.connected


def test_refused_drone_does_not_stall_other(two_fakes):
    a, _ = two_fakes
    dead = make("dead", closed_port())
    la = make("a", a.port)
    dead.start()
    la.start()
    try:
        assert wait_for(lambda: la.connected)
        t0 = time.monotonic()
        time.sleep(2.0)
        n = len(a.rc_frames_since(t0)) / 2.0
        assert RATE * 0.8 <= n <= RATE * 1.2
        assert not dead.connected
    finally:
        dead.stop(land=False)
        la.stop(land=False)


def test_reconnects_after_drone_restart():
    a = FakePluto()
    port = a.port
    la = make("a", port, trims=(1, 2))
    la.start()
    try:
        assert wait_for(lambda: la.connected)
        a.close()
        time.sleep(0.5)
        b = FakePluto(port=port)
        try:
            assert wait_for(lambda: b.connections >= 1 and len(b.rc_frames_since(0)) > 5, 5.0)
            assert [t for _, t in b.trims] == [(1, 2)]
        finally:
            b.close()
    finally:
        la.stop(land=False)


def test_rc_frame_layout_bytes(two_fakes):
    a, _ = two_fakes
    la = make("a", a.port)
    la.start()
    try:
        assert wait_for(lambda: la.connected)
        la.set_rc(roll=1400, pitch=1450, yaw=1550, throttle=1600, aux4=1000)
        assert wait_for(lambda: a.rc_frames_since(0)[-1] ==
                        [1400, 1450, 1600, 1550, 1000, 1000, 1500, 1000])
        struct.pack("<8H", *a.rc_frames_since(0)[-1])
    finally:
        la.stop(land=False)
