import math

from drona_controller.formation.vf_cbf_formation_node import floor_attitude, level_ok, tilt_message


def test_median_ignores_spikes():
    s = [(7.6, 2.2)] * 20 + [(0.0, 0.0)] * 3 + [(40.0, -30.0)] * 2
    r, p = floor_attitude(s)
    assert (r, p) == (7.6, 2.2)


def test_no_samples_is_nan_and_passes():
    r, p = floor_attitude([])
    assert math.isnan(r) and math.isnan(p)
    assert level_ok(r, p, 6.0)


def test_flown_tilts_pass_bad_ones_block():
    for r, p in [(0.4, -0.4), (2.4, -0.7), (-2.0, -0.5), (3.9, -2.8), (1.4, 5.4), (-0.8, 5.3), (5.5, 0.0)]:
        assert level_ok(r, p, 6.0), (r, p)
    for r, p in [(6.6, 1.0), (-7.2, 1.3), (7.7, 2.1), (7.6, 2.2)]:
        assert not level_ok(r, p, 6.0), (r, p)


def test_off():
    assert level_ok(20.0, 20.0, 0.0)


def test_message_names_drone_and_angles():
    m = tilt_message('pluto_5', 7.6, 2.2, 6.0)
    assert 'pluto_5' in m and '+7.6' in m and '+2.2' in m and '7.9 > 6' in m
