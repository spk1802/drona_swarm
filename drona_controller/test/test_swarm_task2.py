import importlib.util
import math
import os

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
BOX = (2.13 / 2 - 0.3, 2.74 / 2 - 0.3)


def _launch():
    path = os.path.join(HERE, '..', 'launch', 'hw', 'hw_swarm_task2.launch.py')
    spec = importlib.util.spec_from_file_location('hw_swarm_task2', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_ring_slots_start_at_image_top_and_go_ccw():
    m = _launch()
    s = m.ring_slots(2, 0.0, 0.0, 0.5)
    assert s[0] == pytest.approx((0.5, 0.0)) and s[1] == pytest.approx((-0.5, 0.0), abs=1e-9)
    s3 = m.ring_slots(3, 0.1, 0.0, 0.5)
    assert s3[1][1] > 0 > s3[2][1]


def test_default_rings_pass_with_gap_and_speed():
    m = _launch()
    gap, speed = m.check_ring(2, 0.0, 0.0, 0.5, 30.0, 0.352, BOX, 0.25)
    assert gap == pytest.approx(1.0) and speed == pytest.approx(2 * math.pi * 0.5 / 30)
    gap3, _ = m.check_ring(3, 0.0, 0.0, 0.5, 30.0, 0.352, BOX, 0.25)
    assert gap3 == pytest.approx(math.sqrt(3) * 0.5)
    assert m.check_ring(2, 0.0, 0.0, 0.5, 0.0, 0.352, BOX, 0.25)[1] == 0.0


@pytest.mark.parametrize('n, cx, r, period, why', [
    (2, 0.0, 0.15, 30.0, 'below the collision distance'),
    (2, 0.0, 0.9, 30.0, 'leaves the arena box'),
    (2, 0.3, 0.6, 30.0, 'leaves the arena box'),
    (2, 0.0, 0.5, 10.0, 'over max_ring_speed'),
    (2, 0.0, 0.0, 30.0, 'must be > 0'),
])
def test_bad_rings_are_refused(n, cx, r, period, why):
    m = _launch()
    with pytest.raises(RuntimeError, match=why):
        m.check_ring(n, cx, 0.0, r, period, 0.352, BOX, 0.25)


def test_task2_args_drop_the_line_ones_and_add_the_ring():
    m = _launch()
    assert 'delta' not in m.ARGS and 'slot_order' not in m.ARGS and 'line_dir' not in m.ARGS
    for k in ('circle_radius', 'circle_period', 'ccw', 'k_wave', 'k_sigma', 'max_ring_speed', 'drones', 'video'):
        assert k in m.ARGS
