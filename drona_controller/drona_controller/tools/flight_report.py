#!/usr/bin/env python3
import csv
import json
import os
import sys

import numpy as np

AIRBORNE = ('TAKEOFF', 'HOLD')
MODE_COLOURS = {'WAIT_LOCK': '#dddddd', 'TAKEOFF': '#cfe8ff', 'HOLD': '#d8f5d0', 'LAND': '#ffe0c0',
                'LANDED': '#eeeeee'}


def _from_run_csv(path):
    with open(path) as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        return rows
    drones = [k[:-len('_est_x')] for k in rows[0] if k.endswith('_est_x')]
    if len(drones) != 1:
        raise SystemExit(f'{path}: flight_report needs one drone, run.csv has {drones}')
    ns = drones[0]
    sp_key = 'sp' if any(r[f'{ns}_sp_x'] not in ('', 'nan') for r in rows) else 'ref'
    out = []
    for r in rows:
        o = {'t': r['t'], 'mode': r[f'{ns}_mode'], 'vision_ok': r[f'{ns}_vision_ok']}
        for c in 'xyz':
            o[c] = r[f'{ns}_est_{c}']
            o[f'sp_{c}'] = r[f'{ns}_{sp_key}_{c}']
        out.append(o)
    return out


def load(flight_dir):
    legacy = os.path.join(flight_dir, 'flight.csv')
    if os.path.isfile(legacy):
        with open(legacy) as fh:
            rows = list(csv.DictReader(fh))
    else:
        rows = _from_run_csv(os.path.join(flight_dir, 'run.csv'))
    meta = {}
    if os.path.exists(os.path.join(flight_dir, 'meta.json')):
        with open(os.path.join(flight_dir, 'meta.json')) as fh:
            meta = json.load(fh)
    if not rows:
        raise SystemExit(f'{flight_dir}: flight.csv / run.csv has no rows')
    cols = {k: [r[k] for r in rows] for k in rows[0]}
    num = {}
    for k, v in cols.items():
        if k == 'mode':
            continue
        num[k] = np.array([float(x) if x not in ('', 'nan') else np.nan for x in v])
    num['t'] = num['t'] - num['t'][0]
    return num, np.array(cols['mode']), meta


def point_to_polyline(p, poly):
    if len(poly) == 1:
        return np.linalg.norm(p - poly[0], axis=1)
    best = np.full(len(p), np.inf)
    for a, b in zip(poly[:-1], poly[1:]):
        ab = b - a
        L2 = float(ab @ ab)
        t = np.zeros(len(p)) if L2 < 1e-12 else np.clip((p - a) @ ab / L2, 0.0, 1.0)
        d = np.linalg.norm(p - (a + t[:, None] * ab), axis=1)
        best = np.minimum(best, d)
    return best


def stats(v):
    v = v[np.isfinite(v)]
    if len(v) == 0:
        return None
    return {'n': int(len(v)), 'mean': float(np.mean(v)), 'rms': float(np.sqrt(np.mean(v ** 2))),
            'p95': float(np.percentile(v, 95)), 'max': float(np.max(v))}


def fmt(name, s):
    if s is None:
        return f'  {name:<26} no samples'
    return (f"  {name:<26} mean {s['mean'] * 100:6.1f}  rms {s['rms'] * 100:6.1f}  p95 {s['p95'] * 100:6.1f}  "
            f"max {s['max'] * 100:6.1f} cm   ({s['n']} samples)")


def shade_modes(ax, t, mode):
    start = 0
    for i in range(1, len(mode) + 1):
        if i == len(mode) or mode[i] != mode[start]:
            ax.axvspan(t[start], t[min(i, len(t) - 1)], color=MODE_COLOURS.get(mode[start], '#ffffff'),
                       alpha=0.6, lw=0)
            start = i


def report(flight_dir):
    d, mode, meta = load(flight_dir)
    t = d['t']
    act = np.stack([d['x'], d['y'], d['z']], axis=1)
    sp = np.stack([d['sp_x'], d['sp_y'], d['sp_z']], axis=1)
    air = np.isin(mode, AIRBORNE)
    hold = mode == 'HOLD'

    wps = np.array(meta.get('waypoints', []), float).reshape(-1, 3)
    start = np.array(meta.get('takeoff_point', [0.0, 0.0, meta.get('target_z', 0.5)]), float)
    planned = np.vstack([start[None, :], wps]) if len(wps) else start[None, :]

    track_h = np.linalg.norm(act[:, :2] - sp[:, :2], axis=1)
    track_z = np.abs(act[:, 2] - sp[:, 2])
    track_3d = np.linalg.norm(act - sp, axis=1)
    cross = point_to_polyline(act, planned)

    lines = [f'Flight report: {flight_dir}',
             f"duration {t[-1]:.1f} s, airborne {np.sum(np.diff(t, prepend=t[0])[air]):.1f} s, "
             f"HOLD {np.sum(np.diff(t, prepend=t[0])[hold]):.1f} s, {len(t)} samples",
             f"waypoints {wps.tolist() if len(wps) else 'none'}",
             f"modes seen: {' -> '.join(m for m in dict.fromkeys(mode.tolist()) if m)}", '']
    for label, m in (('Airborne (TAKEOFF + HOLD)', air), ('HOLD only', hold)):
        lines.append(label + ':')
        lines.append(fmt('tracking error horizontal', stats(track_h[m])))
        lines.append(fmt('tracking error z', stats(track_z[m])))
        lines.append(fmt('tracking error 3D', stats(track_3d[m])))
        lines.append(fmt('cross-track (planned path)', stats(cross[m])))
        lines.append('')
    if 'vision_ok' in d:
        vo = d['vision_ok'][air]
        if len(vo):
            lines.append(f'WhyCon lock while airborne: {100 * np.nanmean(vo):.1f} % of samples')
    lines.append('Frame: origin arena centre, +X image top, +Y image left, +Z up. Tracking error = actual - '
                 'setpoint; cross-track = distance to the planned path.')
    text = '\n'.join(lines)
    with open(os.path.join(flight_dir, 'report.txt'), 'w') as fh:
        fh.write(text + '\n')
    print(text)

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        print('matplotlib not available: no plots')
        return

    fig, ax = plt.subplots(figsize=(7, 6))
    ax.plot(-planned[:, 1], planned[:, 0], 'k--', lw=1.2, label='planned path')
    ax.plot(-sp[air, 1], sp[air, 0], '-', color='tab:blue', lw=1.5, label='commanded setpoint')
    ax.plot(-act[air, 1], act[air, 0], '-', color='tab:red', lw=1.2, label='actual (airborne)')
    ax.plot(-act[~air, 1], act[~air, 0], '.', color='0.6', ms=2, label='actual (on ground / landing)')
    if len(wps):
        ax.plot(-wps[:, 1], wps[:, 0], 'ko', ms=5)
        for i, w in enumerate(wps):
            ax.annotate(str(i + 1), (-w[1], w[0]), textcoords='offset points', xytext=(5, 5), fontsize=8)
    ax.set_xlabel('image right  (-Y)  [m]')
    ax.set_ylabel('image top  (+X)  [m]')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title('Top view (as seen by the camera)')
    fig.tight_layout()
    fig.savefig(os.path.join(flight_dir, 'top_view.png'), dpi=130)
    plt.close(fig)

    fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for ax, i, name in zip(axs, range(3), ('x (image top) [m]', 'y (image left) [m]', 'z (height) [m]')):
        shade_modes(ax, t, mode)
        ax.plot(t, sp[:, i], color='tab:blue', lw=1.5, label='setpoint')
        ax.plot(t, act[:, i], color='tab:red', lw=1.0, label='actual')
        ax.set_ylabel(name)
        ax.grid(True, alpha=0.3)
    axs[0].legend(fontsize=8, loc='upper right')
    axs[-1].set_xlabel('time [s]   (shading: grey WAIT_LOCK, blue TAKEOFF, green HOLD, orange LAND)')
    fig.tight_layout()
    fig.savefig(os.path.join(flight_dir, 'position_time.png'), dpi=130)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 4))
    shade_modes(ax, t, mode)
    ax.plot(t, np.where(air, track_h, np.nan) * 100, label='tracking error horizontal')
    ax.plot(t, np.where(air, track_z, np.nan) * 100, label='tracking error z')
    ax.plot(t, np.where(air, cross, np.nan) * 100, label='cross-track (planned path)')
    ax.set_xlabel('time [s]')
    ax.set_ylabel('error [cm]')
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(flight_dir, 'error_time.png'), dpi=130)
    plt.close(fig)
    print(f'Plots: {flight_dir}/top_view.png, position_time.png, error_time.png')


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    argv = [a for a in argv if not a.startswith('--ros-args')]
    if not argv:
        raise SystemExit('usage: flight_report <flight_dir>')
    report(argv[0])


if __name__ == '__main__':
    main()
