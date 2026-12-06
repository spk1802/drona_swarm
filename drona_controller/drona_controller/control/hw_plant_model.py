import itertools
import math

import numpy as np

from drona_controller.firmware import magis_model as mm
from drona_controller.control.smc_law import AxisGains, SMCConfig, SMCLaw

G, DT = 9.81, 0.02

PLANTS = list(itertools.product([0.5, 0.9], [0.10, 0.25], [0.15], [0.9, 2.0], [0.25, 0.45], [7.6], [1.0]))


class _KF:

    def __init__(self, sigma_a, meas_std, x0):
        self.x = np.array([x0, 0.0])
        self.P = np.diag([meas_std ** 2, 0.1])
        self.q, self.r = sigma_a ** 2, meas_std ** 2

    def predict(self, dt):
        F = np.array([[1.0, dt], [0.0, 1.0]])
        Q = self.q * np.array([[dt ** 4 / 4, dt ** 3 / 2], [dt ** 3 / 2, dt * dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, z):
        S = self.P[0, 0] + self.r
        K = self.P[:, 0] / S
        self.x = self.x + K * (z - self.x[0])
        self.P = self.P - np.outer(K, self.P[0, :])


def smc_controller(params, max_climb=0.15, max_descent=0.15):
    p = params
    law = SMCLaw(SMCConfig(
        xy=AxisGains(p['smc_xy_k'], p['smc_xy_K'], p['smc_xy_Phi'], p['smc_xy_tau'],
                     p['smc_xy_ki'], p['smc_xy_imax']),
        z=AxisGains(p['smc_z_k'], p['smc_z_K'], p['smc_z_Phi'], p['smc_z_tau'],
                    p['smc_z_ki'], p['smc_z_imax']),
        k_v=p['smc_k_v'], v_max_xy=p.get('smc_v_max_xy', 1.0), max_tilt_deg=p['smc_max_tilt_deg'],
        max_climb=max_climb, max_descent=max_descent, z_notch_wn=0.0, dt=DT))

    def step(pos, vel, ref, ref_vel, ref_acc, integrate):
        pitch, roll, vz, _ = law.step(DT, pos, vel, 0.0, ref, ref_vel, ref_acc, integrate=integrate)
        return pitch, -roll, vz
    return step


def pid_controller(kp=88.0, ki=12.0, kd=100.0, scale=0.08, kp_z=1.0, ki_z=0.05,
                   max_climb=0.4, max_descent=0.3):
    st = {'ix': 0.0, 'iy': 0.0, 'iz': 0.0}

    def step(pos, vel, ref, ref_vel, ref_acc, integrate):
        ex, ey, ez = (ref[i] - pos[i] for i in range(3))
        if integrate:
            st['ix'] = float(np.clip(st['ix'] + ex * DT, -5, 5))
            st['iy'] = float(np.clip(st['iy'] + ey * DT, -5, 5))
            st['iz'] = float(np.clip(st['iz'] + ez * DT, -1.5, 1.5))
        up = float(np.clip(kp * ex + ki * st['ix'] - kd * (vel[0] - ref_vel[0]), -250, 250)) * scale
        ur = float(np.clip(kp * ey + ki * st['iy'] - kd * (vel[1] - ref_vel[1]), -250, 250)) * scale
        vz = float(np.clip(kp_z * ez + ki_z * st['iz'] + ref_vel[2], -max_descent, max_climb))
        return up, ur, vz
    return step


def run(controller, plant, T=30.0, seed=0, ref=(0.0, 0.0, 0.5), x0=(0.15, -0.10, 0.40),
        wave_amp=0.0, wave_period=6.2, settle=5.0):
    rng = np.random.default_rng(seed)
    kxy, d_att, tau_att, kz, d_z, wn, zeta = plant
    da, dz = int(round(d_att / DT)), int(round(d_z / DT))
    pos, vel = np.array(x0, float), np.zeros(3)
    att, az = np.zeros(2), 0.0
    bias = np.array([0.15, -0.10])
    hist = [(0.0, 0.0, 0.0)] * (max(da, dz) + 2)
    kfs = [_KF(2.0, 0.02, x0[0]), _KF(2.0, 0.02, x0[1]), _KF(1.5, 0.08, x0[2])]
    queue, t_cam = [], 0.0
    w = 2 * math.pi / wave_period
    tilt, thr_log, exy, ez = [], [], [], []
    for i in range(int(T / DT)):
        t = i * DT
        if t >= t_cam:
            queue.append((t + 0.08, pos + rng.normal(0, [0.01, 0.01, 0.02])))
            t_cam += 1 / 30.0
        for kf in kfs:
            kf.predict(DT)
        while queue and queue[0][0] <= t:
            m = queue.pop(0)[1]
            for j in range(3):
                kfs[j].update(m[j])
        est_p, est_v = [kf.x[0] for kf in kfs], [kf.x[1] for kf in kfs]
        zr = ref[2] + wave_amp * math.sin(w * t)
        r = (ref[0], ref[1], zr)
        rv = (0.0, 0.0, wave_amp * w * math.cos(w * t))
        ra = (0.0, 0.0, -wave_amp * w * w * math.sin(w * t))
        up, ur, vz_req = controller(est_p, est_v, r, rv, ra, est_p[2] > 0.15)
        thr = mm.climb_cms_to_throttle(vz_req * 100.0)
        hist.append((mm.stick_to_angle_deg(mm.angle_deg_to_stick(up)),
                     mm.stick_to_angle_deg(mm.angle_deg_to_stick(ur)),
                     mm.throttle_to_climb_cms(thr) / 100.0))
        c_att, c_z = hist[-1 - da][:2], hist[-1 - dz][2]
        att += DT / (tau_att + DT) * (np.array(c_att) - att)
        acc = kxy * G * np.tan(np.radians(att)) + bias - 0.3 * vel[:2] + rng.normal(0, 0.3, 2)
        az += (wn * wn * (kz * c_z - vel[2]) - 2 * zeta * wn * az) * DT
        vel[:2] += acc * DT
        vel[2] += az * DT
        pos += vel * DT
        if t > settle:
            tilt.append(math.hypot(up, ur))
            thr_log.append(thr)
            exy.append(math.hypot(pos[0] - ref[0], pos[1] - ref[1]))
            ez.append(pos[2] - zr)
    th = np.array(thr_log)
    return {'tilt_p95': float(np.percentile(tilt, 95)),
            'thr_at_limit': float(np.mean((th >= 1700) | (th <= 1290))),
            'xy_rms': float(np.sqrt(np.mean(np.square(exy)))),
            'z_rms': float(np.sqrt(np.mean(np.square(ez)))),
            'z_max': float(np.max(np.abs(ez)))}


def sweep(make_controller, plants=PLANTS, seeds=(0,), **kw):
    rows = [run(make_controller(), p, seed=s, **kw) for p in plants for s in seeds]
    return ({k: max(r[k] for r in rows) for k in rows[0]},
            {k: float(np.median([r[k] for r in rows])) for k in rows[0]})


def fly_assembly(controller, plant, start=(-0.02, -0.28, 0.40), T=30.0, seed=0, vf_speed=0.25, carrot_reset=0.15,
                 form_tol=0.05, box=(0.76, 1.07)):
    from drona_controller.formation import vf_cbf as vc
    rng = np.random.default_rng(seed)
    kxy, d_att, tau_att, kz, d_z, wn, zeta = plant
    da, dz = int(round(d_att / DT)), int(round(d_z / DT))
    vf = vc.VFConfig(formation='line', center=(0.0, 0.0), z0=0.5, line_dir=(0.0, 1.0), delta=0.6, lift_z=0.35,
                     V_c=vf_speed, V_t=vf_speed, v_tot=1.0, V_z=0.15)
    cbf = vc.CBFConfig(R_phys=0.116, margin=0.12, gamma=3.0, gamma_box=2.0, v_max=1.0, v_max_z=0.15, box=box,
                       z_max=1.5 - 0.116, cbf_order=1)
    asm = vc.VFCBFAssembly(1, vf, cbf, DT)
    carrot = vc.Carrot(np.array([start]), DT, a_tau=0.15, reset_dist=carrot_reset)
    pos, vel = np.array(start, float), np.zeros(3)
    att, az = np.zeros(2), 0.0
    bias = np.array([0.15, -0.10])
    hist = [(0.0, 0.0, 0.0)] * (max(da, dz) + 2)
    kfs = [_KF(2.0, 0.02, start[0]), _KF(2.0, 0.02, start[1]), _KF(1.5, 0.08, start[2])]
    queue, t_cam, t_ok, t_formed = [], 0.0, None, None
    xy, speed = [], []
    for i in range(int(T / DT)):
        t = i * DT
        if t >= t_cam:
            queue.append((t + 0.08, pos + rng.normal(0, [0.01, 0.01, 0.02])))
            t_cam += 1 / 30.0
        for kf in kfs:
            kf.predict(DT)
        while queue and queue[0][0] <= t:
            m = queue.pop(0)[1]
            for j in range(3):
                kfs[j].update(m[j])
        est = np.array([[kf.x[0] for kf in kfs]])
        v_safe = asm.step(est, None, P_field=carrot.p, dt=DT)
        pr, vr, ar = carrot.step(v_safe, est, dt=DT, can_reset=est[:, 2] > 0.10)
        up, ur, vz_req = controller(est[0], [kf.x[1] for kf in kfs], pr[0], vr[0], ar[0], True)
        thr = mm.climb_cms_to_throttle(vz_req * 100.0)
        hist.append((mm.stick_to_angle_deg(mm.angle_deg_to_stick(up)),
                     mm.stick_to_angle_deg(mm.angle_deg_to_stick(ur)),
                     mm.throttle_to_climb_cms(thr) / 100.0))
        c_att, c_z = hist[-1 - da][:2], hist[-1 - dz][2]
        att += DT / (tau_att + DT) * (np.array(c_att) - att)
        acc = kxy * G * np.tan(np.radians(att)) + bias - 0.3 * vel[:2] + rng.normal(0, 0.3, 2)
        az += (wn * wn * (kz * c_z - vel[2]) - 2 * zeta * wn * az) * DT
        vel[:2] += acc * DT
        vel[2] += az * DT
        pos += vel * DT
        if asm.stage == 'B':
            e = est[0] - asm.goals()[0]
            ok = math.hypot(e[0], e[1]) <= form_tol and abs(e[2]) <= 0.05
            t_ok = (t_ok if t_ok is not None else t) if ok else None
            if t_formed is None and t_ok is not None and t - t_ok >= 1.0:
                t_formed = t
        xy.append(math.hypot(pos[0], pos[1]))
        speed.append(math.hypot(vel[0], vel[1]))
    last = xy[-int(10 / DT):]
    return {'xy_rms_last10': float(np.sqrt(np.mean(np.square(last)))), 'xy_peak_last10': float(max(last)),
            'speed_peak': float(max(speed)), 'resets': carrot.resets, 'formed_s': t_formed}
