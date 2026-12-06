import math

G = 9.80665


def attitude_flu(roll_deg, pitch_deg, heading_deg, att_signs):
    h = math.radians(heading_deg)
    yaw = math.degrees(math.atan2(math.sin(h), math.cos(h)))
    return (att_signs[0] * roll_deg, att_signs[1] * pitch_deg, att_signs[2] * yaw)


def slant_range(alt_cm, att):
    alt = alt_cm / 100.0
    c = 1.0
    if att is not None:
        c = max(0.5, math.cos(math.radians(att[0])) * math.cos(math.radians(att[1])))
    return max(0.0, alt) / c


def imu_si(acc_raw, gyro_raw, acc_lsb, gyro_div, acc_signs, gyro_signs):
    g = G / acc_lsb
    d = math.radians(1.0) / gyro_div
    acc = tuple(acc_signs[i] * acc_raw[i] * g for i in range(3))
    gyro = tuple(gyro_signs[i] * gyro_raw[i] * d for i in range(3))
    return acc, gyro


class AccCalibrator:

    N = 200

    def __init__(self, acc_lsb):
        self.acc_lsb = float(acc_lsb)
        self.samples = []

    def update(self, acc_raw, armed):
        if armed or len(self.samples) >= self.N:
            return None
        norm = math.sqrt(sum(a * a for a in acc_raw))
        if norm > 0:
            self.samples.append(norm)
        if len(self.samples) == self.N:
            self.acc_lsb = sorted(self.samples)[self.N // 2]
            return self.acc_lsb
        return None
