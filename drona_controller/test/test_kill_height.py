import pytest
import rclpy
from rclpy.parameter import Parameter

from drona_controller.control.pluto_stabilizer import HOLD, LAND, LANDED, PlutoOuterLoopPID


@pytest.fixture
def node():
    rclpy.init()
    n = PlutoOuterLoopPID()
    n.set_parameters([Parameter('kill_height', value=1.5), Parameter('max_height', value=1.0)])
    n.kill_height, n.max_height = 1.5, 1.0
    rc = []
    n.publish_rc = lambda *a, **k: rc.append(a)
    n.rc_sent = rc
    yield n
    n.destroy_node()
    rclpy.shutdown()


def _airborne(n, z, vision):
    n.mode, n.mode_start = HOLD, n.now() - 10.0
    n.curr_z = z
    n.last_state_estimate_time = n.now()
    n.vision_ok = vision
    n.vision_ok_since = n.now() - 5.0 if vision else None
    n.vision_lost_since = None if vision else n.now() - 0.2


def test_no_motor_cut_without_a_camera_fix(node):
    _airborne(node, 1.6, vision=False)
    node.control_loop()
    assert node.mode == LAND
    assert not any(a[3] == 1000 and a[4] == 1000 for a in node.rc_sent)


def test_motor_cut_with_a_camera_fix(node):
    _airborne(node, 1.6, vision=True)
    node.control_loop()
    assert node.mode == LANDED
    assert node.rc_sent[-1][3:5] == (1000, 1000)


def test_stale_estimate_does_not_cut(node):
    _airborne(node, 1.6, vision=True)
    node.last_state_estimate_time = node.now() - 5.0
    node.control_loop()
    assert node.mode == LAND
