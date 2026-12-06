import pytest

from drona_controller.missions.collision_check import (VERTICAL_AXIS, ContactLog, find_collisions, pair_gaps,
                                                       split_distance)


def test_split_distance_per_frame():
    assert split_distance((0, 0, 0), (0.3, 0.4, 0.05), VERTICAL_AXIS['arena']) == pytest.approx((0.5, 0.05))
    assert split_distance((2.9, 0.1, 0), (3.0, 0.1, 0.12), VERTICAL_AXIS['camera']) == pytest.approx((0.12, 0.1))


def test_cylinder_not_sphere():
    pos = {'a': (0, 0, 1.0), 'b': (0.05, 0, 1.2), 'c': (0.6, 0, 1.0), 'd': None}
    assert find_collisions(pos) == []
    pos['b'] = (0.05, 0, 1.05)
    hits = find_collisions(pos)
    assert [(a, b) for a, b, _, _ in hits] == [('a', 'b')]


def test_each_contact_reported_once_and_rearmed():
    log = ContactLog(0.15, 0.10)
    near = {('a', 'b'): (0.10, 0.02)}
    far = {('a', 'b'): (0.40, 0.02)}
    assert len(log.update(near)) == 1
    assert log.update(near) == []
    assert log.update(far) == []
    assert len(log.update(near)) == 1
    assert log.count[('a', 'b')] == 2
    assert log.closest[('a', 'b')] == pytest.approx((0.10, 0.02))


def test_closest_ignores_pairs_at_different_heights():
    log = ContactLog(0.15, 0.10)
    log.update({('a', 'b'): (0.05, 0.30)})
    assert ('a', 'b') not in log.closest


def test_flown_054917_contact_values():
    gaps = pair_gaps({'pluto_2': (0.0, 0.0, 0.90), 'pluto_4': (0.148, 0.0, 0.884)})
    assert ContactLog(0.15, 0.10).update(gaps)[0][0] == ('pluto_2', 'pluto_4')
