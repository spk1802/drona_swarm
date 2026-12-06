import math
import struct

from magis_ros_controller.msp_analog import as_list, is_valid, parse_analog


def firmware_reply(vbat_mv, ma, mah_drawn, mah_remain, soc, warn):
    return struct.pack('<HHHHBB', vbat_mv, ma, mah_drawn, mah_remain, soc, warn)


def test_ten_byte_layout():
    v = parse_analog(firmware_reply(3912, 4150, 123, 412, 74, 0))
    assert v == {'vbat_v': 3.912, 'current_a': 4.15, 'mah_drawn': 123.0, 'mah_remain': 412.0,
                 'soc_pct': 74.0, 'warn': 0.0}
    assert is_valid(v)


def test_ten_byte_extremes_and_warning():
    v = parse_analog(firmware_reply(0xFFFF, 0xFFFF, 0xFFFF, 0, 100, 2))
    assert v['vbat_v'] == 65.535 and v['current_a'] == 65.535 and v['mah_drawn'] == 65535.0
    assert v['mah_remain'] == 0.0 and v['soc_pct'] == 100.0 and v['warn'] == 2.0
    assert not is_valid(v)


def test_old_seven_byte_layout():
    p = struct.pack('<BHHH', 37, 250, 0x1234, 312)
    v = parse_analog(p)
    assert v['vbat_v'] == 3.7 and v['mah_remain'] == 250.0 and v['current_a'] == 3.12
    assert math.isnan(v['mah_drawn']) and math.isnan(v['soc_pct']) and math.isnan(v['warn'])


def test_drona_three_byte_reading_would_be_wrong():
    p = firmware_reply(3912, 4150, 123, 412, 74, 0)
    assert p[0] / 10.0 != 3.912
    assert parse_analog(p)['vbat_v'] == 3.912


def test_bad_payloads():
    for p in (b'', b'\x01', b'\x01\x02\x03', bytes(6), bytes(8), bytes(9)):
        assert parse_analog(p) is None
    assert all(math.isnan(x) for x in as_list(None))


def test_as_list_order():
    assert as_list(parse_analog(firmware_reply(3800, 1000, 50, 500, 80, 1))) == [3.8, 1.0, 50.0, 500.0, 80.0, 1.0]
