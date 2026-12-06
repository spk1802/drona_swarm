import math
import os

import numpy as np
import pytest
import rclpy

from magis_ros_controller.adaptive_ekf import AdaptiveEKF, EKFConfig, Measurement, SensorSpec
from magis_ros_controller.state_estimator import LinearPositionModel, PlutoStateEstimator

HW = os.path.join(os.path.dirname(__file__), '..', 'config', 'hardware.yaml')


@pytest.fixture
def est():
    rclpy.init(args=['--ros-args', '--params-file', HW, '--log-level', 'fatal'])
    n = PlutoStateEstimator()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_hardware_yaml_uses_accelerometer_at_60_hz(est):
    assert est.use_imu_accel and not est.use_tilt_model
    assert est.publish_rate == 60.0
    assert est._config.reacq_gap == pytest.approx(0.3)


def test_tilt_accel_signs(est):
    est._yaw = 0.0
    est._roll, est._pitch = 0.0, math.radians(5.0)
    a = est._tilt_accel()
    assert a[0] == pytest.approx(9.8 * math.tan(math.radians(5.0))) and abs(a[1]) < 1e-9 and a[2] == 0.0
    est._roll, est._pitch = math.radians(5.0), 0.0
    assert est._tilt_accel()[1] < 0.0
    est._roll, est._pitch = 0.0, math.radians(60.0)
    assert est._tilt_accel()[0] == pytest.approx(9.8 * math.tan(math.radians(25.0)))
    assert est._pitch == pytest.approx(math.radians(60.0))


def test_both_acceleration_models_refused():
    rclpy.init(args=['--ros-args', '--params-file', HW, '-p', 'use_tilt_model:=true', '--log-level', 'fatal'])
    try:
        with pytest.raises(SystemExit):
            PlutoStateEstimator()
    finally:
        rclpy.shutdown()


def _ekf(reacq_gap):
    spec = SensorSpec('whycon', 3, np.square([0.02, 0.02, 0.08]), reset_idx=(0, 1, 2), drives_q=True)
    f = AdaptiveEKF([spec], EKFConfig(sigma_a_xy=1.2, sigma_a_z=1.5, reacq_gap=reacq_gap), np.zeros(9), 0.0)
    m = LinearPositionModel((0, 1, 2))
    for k in range(60):
        f.advance(0.04 * k, np.zeros(3))
        f.update(Measurement('whycon', 0.04 * k, np.zeros(3), m))
    return f, m, 0.04 * 59


def test_first_fix_after_dropout_is_fused_not_gated():
    for gap, first_ok, worst in ((0.0, False, 0.45), (0.3, True, 0.42)):
        f, m, t = _ekf(gap)
        for _ in range(10):
            t += 0.04
            f.advance(t, np.zeros(3))
        xs = []
        for k in range(12):
            res = f.update(Measurement('whycon', t, np.array([0.4, 0.0, 0.0]), m))
            if k == 0:
                assert (res.accepted and res.reason == 'ok') == first_ok
            xs.append(f.x[0])
            t += 0.04
            f.advance(t, np.zeros(3))
        assert (max(xs) > worst) != first_ok
