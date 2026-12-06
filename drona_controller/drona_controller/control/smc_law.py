import math
from dataclasses import dataclass

G = 9.81


def sat(x):
    return -1.0 if x < -1.0 else (1.0 if x > 1.0 else x)


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


@dataclass
class AxisGains:
    k: float
    K: float
    Phi: float
    tau: float
    ki: float = 0.0
    i_max: float = 0.3


class Notch:

    def __init__(self, w, z1, z2, dt):
        k = 2.0 / dt
        a0 = k * k + 2 * z2 * w * k + w * w
        self.b = ((k * k + 2 * z1 * w * k + w * w) / a0, (2 * w * w - 2 * k * k) / a0,
                  (k * k - 2 * z1 * w * k + w * w) / a0)
        self.a = ((2 * w * w - 2 * k * k) / a0, (k * k - 2 * z2 * w * k + w * w) / a0)
        self.reset()

    def reset(self, v=0.0):
        self.x1 = self.x2 = self.y1 = self.y2 = v

    def __call__(self, u):
        b, a = self.b, self.a
        y = b[0] * u + b[1] * self.x1 + b[2] * self.x2 - a[0] * self.y1 - a[1] * self.y2
        self.x2, self.x1, self.y2, self.y1 = self.x1, u, self.y1, y
        return y


@dataclass
class SMCConfig:
    xy: AxisGains
    z: AxisGains
    k_v: float = 4.0
    v_max_xy: float = 0.5
    max_tilt_deg: float = 15.0
    max_climb: float = 0.40
    max_descent: float = 0.30
    z_notch_wn: float = 7.6
    z_notch_zeta: float = 0.12
    z_notch_damp: float = 0.7
    dt: float = 0.02


DEFAULT = SMCConfig(
    xy=AxisGains(k=1.0, K=0.10, Phi=0.08, tau=0.30, ki=0.3, i_max=0.15),
    z=AxisGains(k=2.0, K=0.05, Phi=0.10, tau=0.20, ki=0.2, i_max=0.15),
)


class SMCLaw:
    def __init__(self, cfg: SMCConfig = DEFAULT):
        self.cfg = cfg
        self.notch = (Notch(cfg.z_notch_wn, cfg.z_notch_zeta, cfg.z_notch_damp, cfg.dt)
                      if cfg.z_notch_wn > 0 else None)
        self.reset()

    def reset(self):
        self.ix = self.iy = self.iz = 0.0
        if self.notch is not None:
            self.notch.reset(0.0)

    @staticmethod
    def _axis(s, v_ref, a_ref, g: AxisGains, integ):
        return v_ref + g.tau * a_ref + g.k * s + g.K * sat(s / g.Phi) + g.ki * integ

    @staticmethod
    def _integrate(integ, s, g: AxisGains, dt, frozen):
        if g.ki <= 0.0 or frozen:
            return integ
        lim = g.i_max / g.ki
        return clamp(integ + s * dt, -lim, lim)

    def step(self, dt, pos, vel, yaw, ref_pos, ref_vel, ref_acc, integrate=True):
        c = self.cfg
        sx, sy, sz = (ref_pos[i] - pos[i] for i in range(3))
        vz = self._axis(sz, ref_vel[2], ref_acc[2], c.z, self.iz)
        if self.notch is not None:
            vz = self.notch(vz)
        vz_sat = vz > c.max_climb or vz < -c.max_descent
        vz = clamp(vz, -c.max_descent, c.max_climb)
        vx = self._axis(sx, ref_vel[0], ref_acc[0], c.xy, self.ix)
        vy = self._axis(sy, ref_vel[1], ref_acc[1], c.xy, self.iy)
        h = math.hypot(vx, vy)
        xy_sat = h > c.v_max_xy
        if xy_sat:
            vx, vy = vx * c.v_max_xy / h, vy * c.v_max_xy / h
        ax = c.k_v * (vx - vel[0])
        ay = c.k_v * (vy - vel[1])
        a_lim = G * math.tan(math.radians(c.max_tilt_deg))
        ah = math.hypot(ax, ay)
        if ah > a_lim:
            ax, ay = ax * a_lim / ah, ay * a_lim / ah
            xy_sat = True
        cy, sy_ = math.cos(yaw), math.sin(yaw)
        ab_x = cy * ax + sy_ * ay
        ab_y = -sy_ * ax + cy * ay
        pitch = math.degrees(math.atan2(ab_x, G))
        roll = -math.degrees(math.atan2(ab_y, G))
        if integrate:
            self.ix = self._integrate(self.ix, sx, c.xy, dt, xy_sat)
            self.iy = self._integrate(self.iy, sy, c.xy, dt, xy_sat)
            self.iz = self._integrate(self.iz, sz, c.z, dt, vz_sat)
        return pitch, roll, vz, (sx, sy, sz, vx, vy, vz)
