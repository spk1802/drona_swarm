import math

import numpy as np


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class YawEKF:

    def __init__(self, gyro_noise=0.03, bias_random_walk=0.002,
                 initial_bias_std=0.1, gate_sigma=4.0):
        if not math.isfinite(gyro_noise) or gyro_noise < 0.0:
            raise ValueError('gyro_noise must be finite and non-negative')
        if not math.isfinite(bias_random_walk) or bias_random_walk < 0.0:
            raise ValueError(
                'bias_random_walk must be finite and non-negative')
        if not math.isfinite(initial_bias_std) or initial_bias_std <= 0.0:
            raise ValueError('initial_bias_std must be finite and positive')
        if not math.isfinite(gate_sigma) or gate_sigma <= 0.0:
            raise ValueError('gate_sigma must be finite and positive')

        self.gyro_noise = gyro_noise
        self.bias_random_walk = bias_random_walk
        self.gate_sigma = gate_sigma
        self.yaw = 0.0
        self.gyro_bias = 0.0
        self.initialized = False
        self.P = np.diag([math.pi ** 2, initial_bias_std ** 2])

    @property
    def yaw_variance(self):
        return float(self.P[0, 0])

    def initialize(self, yaw, yaw_std):
        self._validate_measurement(yaw, yaw_std)
        self.yaw = wrap_angle(yaw)
        self.gyro_bias = 0.0
        self.P = np.diag([yaw_std ** 2, self.P[1, 1]])
        self.initialized = True

    def set_reference(self, yaw, yaw_std):
        self._validate_measurement(yaw, yaw_std)
        self.yaw = wrap_angle(yaw)
        self.P[0, 0] = yaw_std ** 2
        self.P[0, 1] = 0.0
        self.P[1, 0] = 0.0
        self.initialized = True

    def predict(self, yaw_rate, dt):
        if not self.initialized:
            return self.yaw
        if not math.isfinite(yaw_rate):
            raise ValueError('yaw_rate must be finite')
        if not math.isfinite(dt) or dt <= 0.0:
            raise ValueError('dt must be finite and positive')

        self.yaw = wrap_angle(
            self.yaw + (yaw_rate - self.gyro_bias) * dt)
        transition = np.array([[1.0, -dt], [0.0, 1.0]])
        bias_q = self.bias_random_walk ** 2
        process_noise = np.array([
            [self.gyro_noise ** 2 * dt + bias_q * dt ** 3 / 3.0,
             -bias_q * dt ** 2 / 2.0],
            [-bias_q * dt ** 2 / 2.0, bias_q * dt],
        ])
        self.P = transition @ self.P @ transition.T + process_noise
        self.P = 0.5 * (self.P + self.P.T)
        return self.yaw

    def update(self, measurement, measurement_std):
        self._validate_measurement(measurement, measurement_std)
        if not self.initialized:
            self.initialize(measurement, measurement_std)
            return True

        innovation = wrap_angle(measurement - self.yaw)
        variance = self.P[0, 0] + measurement_std ** 2
        if innovation ** 2 > self.gate_sigma ** 2 * variance:
            return False

        gain = self.P[:, 0] / variance
        self.yaw = wrap_angle(self.yaw + gain[0] * innovation)
        self.gyro_bias += gain[1] * innovation

        observation = np.array([[1.0, 0.0]])
        identity = np.eye(2)
        correction = identity - np.outer(gain, observation[0])
        noise = measurement_std ** 2
        self.P = (
            correction @ self.P @ correction.T
            + np.outer(gain, gain) * noise
        )
        self.P = 0.5 * (self.P + self.P.T)
        return True

    @staticmethod
    def _validate_measurement(measurement, measurement_std):
        if not math.isfinite(measurement):
            raise ValueError('measurement must be finite')
        if not math.isfinite(measurement_std) or measurement_std <= 0.0:
            raise ValueError('measurement_std must be finite and positive')
