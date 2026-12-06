#!/usr/bin/env python3
import math

RC_RATE8 = 90
RC_EXPO8 = 65
RC_YAW_EXPO8 = 0
YAW_RATE = 0
MAX_ANGLE_DECIDEG = 200
MIDRC = 1500
GYRO_LSB_PER_DPS = 16.4
P8_PIDMAG = 40
YAW_STICK_HOLD_BAND = 300

ALT_HOLD_DEADBAND = 40
ALT_MAX_CLIMB_CMS = 40
ALT_MAX_DESCENT_CMS = 30
ALT_CMD_MAX_CLIMB_CMS = 60
ALT_CMD_MAX_DESCENT_CMS = 30
ALT_GOAL_DECEL_CMSS = 80
ALT_STICK_FULL_TRAVEL = 500
ALT_STICK_ACCEL_CMSS = 100
ALT_VEL_ACCEL_CMSS = 150
ALT_TARGET_LEASH_CM = 50
ALT_LAND_MAX_DESCENT_CMS = 100
P8_PIDALT = 128
P8_PIDVEL, I8_PIDVEL = 120, 45
ALT_LOOP_HZ = 40

TAKEOFF_HEIGHT_CM = 120
LAND_THROTTLE_START = 1300
LAND_RAMP_RATE = 40
LAND_THROTTLE_MIN = 1150
LAND_VEL_STOP = -8
LAND_SETTLE_MS = 300
LAND_CONFIRM_MIN_MS = 1000
LAND_TIMEOUT_MS = 30000


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _curve(table, tmp):
    i = int(tmp // 100)
    i = min(i, len(table) - 2)
    return table[i] + (tmp - i * 100) * (table[i + 1] - table[i]) / 100.0


PITCH_ROLL_LUT = [(2500 + RC_EXPO8 * (i * i - 25)) * i * RC_RATE8 / 2500.0 for i in range(7)]
YAW_LUT = [(2500 + RC_YAW_EXPO8 * (i * i - 25)) * i / 25.0 for i in range(7)]


def stick_to_rccommand(stick):
    tmp = min(abs(stick - MIDRC), 500)
    cmd = _curve(PITCH_ROLL_LUT, tmp)
    return -cmd if stick < MIDRC else cmd


def rccommand_to_angle_deg(cmd):
    return _clamp(2.0 * cmd, -MAX_ANGLE_DECIDEG, MAX_ANGLE_DECIDEG) / 10.0


def stick_to_angle_deg(stick):
    return rccommand_to_angle_deg(stick_to_rccommand(stick))


_INV = []
for _off in range(0, 501):
    _INV.append(stick_to_angle_deg(MIDRC + _off))


def angle_deg_to_stick(angle_deg):
    a = min(abs(angle_deg), MAX_ANGLE_DECIDEG / 10.0)
    lo, hi = 0, 500
    while lo < hi:
        mid = (lo + hi) // 2
        if _INV[mid] < a:
            lo = mid + 1
        else:
            hi = mid
    off = lo
    if off > 0 and abs(_INV[off - 1] - a) < abs(_INV[off] - a):
        off -= 1
    return MIDRC + off if angle_deg >= 0 else MIDRC - off


def yaw_stick_to_rate_dps(stick):
    tmp = min(abs(stick - MIDRC), 500)
    cmd = _curve(YAW_LUT, tmp)
    if stick < MIDRC:
        cmd = -cmd
    return (YAW_RATE + 20) * cmd / 32.0 / (GYRO_LSB_PER_DPS / 4.0)


def heading_hold_rate_dps(heading_err_deg):
    cmd = _clamp(_clamp(heading_err_deg, -30, 30) * P8_PIDMAG, -400, 400)
    return (YAW_RATE + 20) * cmd / 32.0 / (GYRO_LSB_PER_DPS / 4.0)


def throttle_to_climb_cms(throttle):
    d = throttle - MIDRC
    if abs(d) <= ALT_HOLD_DEADBAND:
        return 0.0
    max_rate = ALT_MAX_CLIMB_CMS if d > 0 else ALT_MAX_DESCENT_CMS
    rate = _clamp((abs(d) - ALT_HOLD_DEADBAND) * max_rate / (ALT_STICK_FULL_TRAVEL - ALT_HOLD_DEADBAND),
                  0, max_rate)
    return rate if d > 0 else -rate


def climb_cms_to_throttle(v_cms):
    if abs(v_cms) < 0.5:
        return MIDRC
    max_rate = ALT_MAX_CLIMB_CMS if v_cms > 0 else ALT_MAX_DESCENT_CMS
    v = min(abs(v_cms), max_rate)
    off = ALT_HOLD_DEADBAND + v * (ALT_STICK_FULL_TRAVEL - ALT_HOLD_DEADBAND) / max_rate
    return int(round(MIDRC + off if v_cms > 0 else MIDRC - off))


class AltHold:

    def __init__(self):
        self.reset(0.0)

    def reset(self, est_alt_cm):
        self.target = est_alt_cm
        self.rate = 0.0
        self.vel_sp = 0.0
        self.goal = None
        self.vel_i = 0.0
        self.adjust = 0.0
        self._acc = 0.0

    def set_goal(self, alt_cm):
        self.goal = alt_cm

    def update(self, dt, stick, est_alt_cm, est_vel_cms, landing=False, ground_idle=False):
        self._acc += dt
        if self._acc >= 1.0 / ALT_LOOP_HZ:
            ctrl_dt = min(self._acc, 0.05)
            self._acc = 0.0
            self._step(ctrl_dt, stick, est_alt_cm, est_vel_cms, landing, ground_idle)
        return _clamp(1500 + self.adjust, 1100, 2000)

    def _step(self, dt, stick, est_alt, est_vel, landing, ground_idle):
        if ground_idle:
            self.reset(est_alt)
            return
        d = stick - MIDRC
        if landing:
            set_vel = _clamp(d / 4.0, -ALT_LAND_MAX_DESCENT_CMS, 0)
        else:
            set_vel = throttle_to_climb_cms(stick)
        if set_vel != 0:
            self.goal = None
        profile = set_vel
        if self.goal is not None:
            rem = self.goal - self.target
            stop = math.sqrt(2.0 * ALT_GOAL_DECEL_CMSS * abs(rem))
            profile = min(stop, ALT_CMD_MAX_CLIMB_CMS) if rem > 0 else -min(stop, ALT_CMD_MAX_DESCENT_CMS)
        step = ALT_STICK_ACCEL_CMSS * dt
        self.rate += _clamp(profile - self.rate, -step, step)
        nxt = self.target + self.rate * dt
        if not ((self.rate > 0 and nxt > est_alt + ALT_TARGET_LEASH_CM)
                or (self.rate < 0 and nxt < est_alt - ALT_TARGET_LEASH_CM)):
            self.target = nxt
        if self.goal is not None and abs(self.goal - self.target) < 1.0 and abs(self.rate) <= 2 * step:
            self.target, self.rate, self.goal = self.goal, 0.0, None

        err = _clamp(self.target - est_alt, -500, 500)
        max_climb = ALT_CMD_MAX_CLIMB_CMS if self.goal is not None else ALT_MAX_CLIMB_CMS
        max_desc = (ALT_LAND_MAX_DESCENT_CMS if landing
                    else ALT_CMD_MAX_DESCENT_CMS if self.goal is not None else ALT_MAX_DESCENT_CMS)
        demand = _clamp(self.rate + P8_PIDALT * err / 128.0, -max_desc, max_climb)
        vstep = ALT_VEL_ACCEL_CMSS * dt
        self.vel_sp += _clamp(demand - self.vel_sp, -vstep, vstep)

        verr = self.vel_sp - est_vel
        p = _clamp(P8_PIDVEL * verr / 32.0, -300, 300)
        self.vel_i = _clamp(self.vel_i + I8_PIDVEL * verr, -8192 * 300, 8192 * 300)
        self.adjust = p + self.vel_i / 8192.0
