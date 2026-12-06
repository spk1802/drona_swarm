import math
import struct

from pluto_swarm_bridge.convert import AccCalibrator, attitude_flu, imu_si, slant_range
from pluto_swarm_bridge.pluto_msp import (MSP_ALTITUDE, MSP_ANALOG, MSP_ATTITUDE, MSP_RAW_IMU,
                                          MSP_SET_RAW_RC, MspParser, PlutoLink, clamp_rc,
                                          decode, msp_frame)


def resp(cmd, payload, good=True):
    chk = len(payload) ^ cmd
    for b in payload:
        chk ^= b
    return b"$M>" + bytes([len(payload), cmd]) + payload + bytes([chk if good else chk ^ 0xFF])


def test_msp_frame_checksum():
    assert msp_frame(108) == b"$M<\x00\x6c\x6c"
    f = msp_frame(MSP_SET_RAW_RC, struct.pack("<8H", *[1500] * 8))
    assert f[:3] == b"$M<" and f[3] == 16 and f[4] == 200
    chk = 0
    for b in f[3:-1]:
        chk ^= b
    assert f[-1] == chk


def test_parser_split_garbage_badcrc():
    att = resp(MSP_ATTITUDE, struct.pack("<hhh", -125, 30, 90))
    alt = resp(MSP_ALTITUDE, struct.pack("<ih", 150, 0))
    bad = resp(MSP_ALTITUDE, struct.pack("<ih", 999, 0), good=False)
    err = b"$M!\x00\x6c\x6c"
    stream = b"\x00\xffjunk$" + att + bad + err + b"$Mx" + alt
    p = MspParser()
    got = []
    for i in range(len(stream)):
        got += p.feed(stream[i:i + 1])
    assert [c for c, _ in got] == [MSP_ATTITUDE, MSP_ALTITUDE]
    assert decode(*got[1])["alt_cm"] == 150
    assert MspParser().feed(stream) == got
    p2 = MspParser()
    assert p2.feed(stream[:20]) + p2.feed(stream[20:]) == got


def test_decode_signs():
    a = decode(MSP_ATTITUDE, struct.pack("<hhh", -125, -30, 270))
    assert a == {"roll_deg": -12.5, "pitch_deg": -3.0, "heading_deg": 270.0}
    assert decode(MSP_ALTITUDE, struct.pack("<ih", -42, -7)) == {"alt_cm": -42, "vario_cms": -7}
    imu = decode(MSP_RAW_IMU, struct.pack("<9h", -1, 2, 512, -164, 0, 164, 0, 0, 0))
    assert imu["acc"] == (-1, 2, 512) and imu["gyro"] == (-164, 0, 164)
    assert decode(MSP_RAW_IMU, struct.pack("<6h", 1, 2, 3, 4, 5, 6))["gyro"] == (4, 5, 6)
    b = decode(MSP_ANALOG, struct.pack("<HHHHBB", 37, 1, 2, 3, 80, 1))
    assert (b["vbat_raw"], b["soc"], b["batt_warn"]) == (37, 80, 1)
    assert decode(MSP_ATTITUDE, b"\x00") == {}


def test_conversions_match_pluto_msp_bridge():
    r, p, y = attitude_flu(-12.5, 3.0, 270.0, [1, -1, -1])
    assert (r, p) == (-12.5, -3.0) and math.isclose(y, 90.0)
    assert math.isclose(attitude_flu(0, 0, 180.0, [1, -1, -1])[2], -180.0, abs_tol=1e-9) or \
        math.isclose(attitude_flu(0, 0, 180.0, [1, -1, -1])[2], 180.0, abs_tol=1e-9)
    assert slant_range(150, None) == 1.5
    assert math.isclose(slant_range(150, (60.0, 60.0)), 1.5 / 0.5)
    assert math.isclose(slant_range(100, (10.0, 0.0)), 1.0 / math.cos(math.radians(10)))
    assert slant_range(-20, (0.0, 0.0)) == 0.0
    acc, gyro = imu_si((0, 0, 512), (164, 0, -164), 512.0, 16.4, [1, 1, 1], [1, -1, 1])
    assert math.isclose(acc[2], 9.80665)
    assert math.isclose(gyro[0], math.radians(10)) and math.isclose(gyro[2], -math.radians(10))


def test_acc_calibration_disarmed_only():
    c = AccCalibrator(512.0)
    for _ in range(50):
        assert c.update((0, 0, 1000), armed=True) is None
    res = [c.update((0, 0, 256), armed=False) for _ in range(200)]
    assert res[-1] == 256.0 and all(r is None for r in res[:-1]) and c.acc_lsb == 256.0
    assert c.update((0, 0, 999), armed=False) is None and c.acc_lsb == 256.0


def test_outgoing_packet_and_clamp():
    link = PlutoLink("t", "127.0.0.1", key_file="", aux=(1000, 1000, 1500), log=lambda m: None)
    link.set_rc(roll=1400, pitch=2500, yaw=1550, throttle=1600, aux4=1500)
    out = link.build_outgoing(0.0, cycle=1)
    frames = MspParser()
    got = frames.feed(out.replace(b"$M<", b"$M>"))
    cmds = [c for c, _ in got]
    assert cmds == [MSP_SET_RAW_RC, MSP_ATTITUDE, MSP_ALTITUDE, MSP_RAW_IMU]
    rc = struct.unpack("<8H", got[0][1])
    assert rc == (1400, 2100, 1600, 1550, 1000, 1000, 1500, 1500)
    assert MSP_ANALOG in [c for c, _ in MspParser().feed(
        link.build_outgoing(0.0, cycle=25).replace(b"$M<", b"$M>"))]
    assert clamp_rc(0) == 900 and clamp_rc(5000) == 2100


def test_kill_blocks_rearm_and_takeoff():
    link = PlutoLink("t", "127.0.0.1", key_file="", log=lambda m: None)
    link.set_rc(aux4=1500)
    assert link.armed
    link.send_command(1)
    link.kill()
    assert not link.armed
    link.set_rc(roll=1600, aux4=1800)
    assert not link.armed
    link.send_command(1)
    link.send_command(2)
    got = MspParser().feed(link.build_outgoing(0.0, 1).replace(b"$M<", b"$M>"))
    assert [struct.unpack("<H", p)[0] for c, p in got if c == 217] == [2]
    assert struct.unpack("<8H", got[0][1])[0] == 1600
