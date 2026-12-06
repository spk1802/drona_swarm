#!/usr/bin/env python3
"""Plots for one run_logger run folder (LOGGING.md): sim and hardware, 1..N drones.

    python3 scripts/plot_run.py <log_dir>/<run_name>/            -> <run>/plots/*.png
    python3 scripts/plot_run.py <run> --show                      (also opens the figures)

  axes_<drone>.png      reference / estimate / camera measurement per axis (x, y, z)
  error.png             |ref - est| in xy and z vs time, every drone
  top_view.png          xy paths (reference dashed, estimate solid), arena box from meta.json
  z_wave.png            z reference vs estimate per drone, wave part shaded
  min_distance.png      minimum inter-drone distance (N >= 2)
  vision_timeline.png   vision lost spans per drone + events.csv
  battery.png           battery voltage per drone (hardware only: NaN in sim)
  rc_effort.png         RC roll / pitch around 1500 and throttle per drone
A plot without data (battery in sim, distance with one drone) is skipped and named.
Needs numpy + matplotlib only.
"""
import argparse
import csv
import json
import os
import sys

import matplotlib
import numpy as np

SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
REF = '#191919'
MEAS = '#666666'
LOST = '#ec4647'
GRID = '#e6e6e6'


def load(run):
    with open(os.path.join(run, 'run.csv')) as fh:
        rows = list(csv.reader(fh))
    if len(rows) < 2:
        raise SystemExit(f'{run}/run.csv has no rows')
    cols, data = rows[0], rows[1:]
    d = {}
    for j, c in enumerate(cols):
        vals = [r[j] if j < len(r) else 'nan' for r in data]
        try:
            d[c] = np.array([float(v) for v in vals])
        except ValueError:
            d[c] = np.array(vals, dtype=object)
    events = []
    if os.path.isfile(os.path.join(run, 'events.csv')):
        with open(os.path.join(run, 'events.csv')) as fh:
            events = list(csv.DictReader(fh))
    meta = {}
    if os.path.isfile(os.path.join(run, 'meta.json')):
        with open(os.path.join(run, 'meta.json')) as fh:
            meta = json.load(fh)
    drones = [c[:-len('_est_x')] for c in cols if c.endswith('_est_x')]
    return d, events, meta, drones


def style(ax, ylabel=None):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color('#9c9c9c')
    ax.tick_params(colors='#666666', labelsize=8)
    if ylabel:
        ax.set_ylabel(ylabel, color='#191919', fontsize=9)


def spans(t, mask):
    """[(t_start, t_end)] where mask is true."""
    out, start = [], None
    for i, m in enumerate(mask):
        if m and start is None:
            start = t[i]
        if not m and start is not None:
            out.append((start, t[i]))
            start = None
    if start is not None:
        out.append((start, t[-1]))
    return out


def has(a):
    return a.dtype != object and np.isfinite(a).any()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run', help='run folder with run.csv (events.csv, meta.json)')
    ap.add_argument('--out', default='', help='output folder (default <run>/plots)')
    ap.add_argument('--show', action='store_true')
    a = ap.parse_args(argv)
    if not a.show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 9, 'axes.titlesize': 10, 'axes.titleweight': 'regular',
                         'legend.frameon': False, 'legend.fontsize': 8, 'figure.dpi': 110})

    d, events, meta, drones = load(a.run)
    out = a.out or os.path.join(a.run, 'plots')
    os.makedirs(out, exist_ok=True)
    t = d['t']
    col = {ns: SERIES[i % len(SERIES)] for i, ns in enumerate(drones)}
    title = f"{os.path.basename(os.path.normpath(a.run))}  ({'sim' if meta.get('sim') else 'hardware'}, " \
            f"{len(drones)} drone{'s' if len(drones) > 1 else ''})"
    wrote, skipped = [], []

    def save(fig, name):
        fig.suptitle(title, fontsize=9, color='#666666', x=0.01, ha='left')
        fig.tight_layout()
        fig.savefig(os.path.join(out, name))
        wrote.append(name)
        if not a.show:
            plt.close(fig)

    part = d.get('part', np.array(['none'] * len(t), dtype=object))
    wave = np.array([p == 'wave' for p in part])

    for ns in drones:
        fig, axs = plt.subplots(3, 1, figsize=(9, 6.5), sharex=True)
        for ax, c in zip(axs, 'xyz'):
            style(ax, f'{c} (m)')
            if has(d[f'{ns}_meas_{c}']):
                ax.plot(t, d[f'{ns}_meas_{c}'], '.', ms=2.5, color=MEAS, label='camera measurement')
            ax.plot(t, d[f'{ns}_ref_{c}'], '--', lw=1.5, color=REF, label='reference')
            ax.plot(t, d[f'{ns}_est_{c}'], '-', lw=2, color=col[ns], label='estimate')
            if has(d[f'{ns}_gt_{c}']):
                ax.plot(t, d[f'{ns}_gt_{c}'], ':', lw=1.5, color='#6a4ce2', label='ground truth (sim)')
        axs[0].set_title(f'{ns}: reference, estimate and measurement per axis', loc='left')
        axs[0].legend(loc='lower right', bbox_to_anchor=(1.0, 1.0), ncol=4)
        axs[-1].set_xlabel('t (s)')
        save(fig, f'axes_{ns}.png')

    fig, axs = plt.subplots(2, 1, figsize=(9, 5), sharex=True)
    for ax, lab in zip(axs, ('xy error |ref - est| (cm)', 'z error |ref - est| (cm)')):
        style(ax, lab)
    for ns in drones:
        exy = np.hypot(d[f'{ns}_ref_x'] - d[f'{ns}_est_x'], d[f'{ns}_ref_y'] - d[f'{ns}_est_y']) * 100
        ez = np.abs(d[f'{ns}_ref_z'] - d[f'{ns}_est_z']) * 100
        axs[0].plot(t, exy, lw=1.5, color=col[ns], label=ns)
        axs[1].plot(t, ez, lw=1.5, color=col[ns], label=ns)
    for s, e in spans(t, wave):
        for ax in axs:
            ax.axvspan(s, e, color='#f2f2f2', zorder=0)
    axs[0].set_title('Tracking error (grey band: wave part)', loc='left')
    axs[0].legend(loc='lower right', bbox_to_anchor=(1.0, 1.0), ncol=min(len(drones), 4))
    axs[-1].set_xlabel('t (s)')
    save(fig, 'error.png')

    fig, ax = plt.subplots(figsize=(7, 6.5))
    style(ax)
    ar = meta.get('arena') or {}
    sx, sy = ar.get('size_x'), ar.get('size_y')
    if isinstance(sx, (int, float)) and isinstance(sy, (int, float)) and np.isfinite([sx, sy]).all():
        ax.add_patch(matplotlib.patches.Rectangle((-sy / 2, -sx / 2), sy, sx, fill=False, ec='#9c9c9c', lw=1,
                                                  ls='-', label='arena'))
    for ns in drones:
        ax.plot(-d[f'{ns}_ref_y'], d[f'{ns}_ref_x'], '--', lw=1.2, color=REF)
        ax.plot(-d[f'{ns}_est_y'], d[f'{ns}_est_x'], '-', lw=1.8, color=col[ns], label=ns)
        ok = np.isfinite(d[f'{ns}_est_x'])
        if ok.any():
            i = np.argmax(ok)
            ax.plot(-d[f'{ns}_est_y'][i], d[f'{ns}_est_x'][i], 'o', ms=8, mfc='white', mec=col[ns], mew=2)
    ax.plot([], [], '--', color=REF, label='reference')
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('-y (m)   (image left <- -> right)')
    ax.set_ylabel('x (m)   (image top)')
    ax.set_title('Top view (as the camera sees it; o = start)', loc='left')
    ax.legend(loc='upper right', fontsize=8)
    save(fig, 'top_view.png')

    fig, axs = plt.subplots(len(drones), 1, figsize=(9, 1.8 + 1.5 * len(drones)), sharex=True, squeeze=False)
    for ax, ns in zip(axs[:, 0], drones):
        style(ax, f'{ns} z (m)')
        for s, e in spans(t, wave):
            ax.axvspan(s, e, color='#f2f2f2', zorder=0)
        ax.plot(t, d[f'{ns}_ref_z'], '--', lw=1.3, color=REF, label='reference')
        ax.plot(t, d[f'{ns}_est_z'], '-', lw=1.8, color=col[ns],
                label='estimate' if len(drones) == 1 else 'estimate (drone colour)')
        if wave.any():
            ez = np.abs(d[f'{ns}_ref_z'] - d[f'{ns}_est_z'])[wave] * 100
            ez = ez[np.isfinite(ez)]
            if ez.size:
                ax.text(0.01, 0.92, f'wave: mean |z err| {ez.mean():.1f} cm, max {ez.max():.1f} cm',
                        transform=ax.transAxes, fontsize=8, color='#191919', va='top')
    axs[0, 0].set_title('z wave tracking (grey band: wave part)', loc='left')
    axs[0, 0].legend(loc='lower right', bbox_to_anchor=(1.0, 1.0), ncol=2)
    axs[-1, 0].set_xlabel('t (s)')
    save(fig, 'z_wave.png')

    if len(drones) >= 2 and has(d['min_neighbor_dist']):
        fig, ax = plt.subplots(figsize=(9, 3.2))
        style(ax, 'min distance (m)')
        ax.plot(t, d['min_neighbor_dist'], lw=2, color=SERIES[0], label='min centre distance (estimates)')
        ds = next((v.get('d_s') for v in ((meta.get('controller') or {}).get('params') or {}).values()
                   if isinstance(v, dict) and isinstance(v.get('d_s'), (int, float))), None)
        if isinstance(ds, (int, float)):
            ax.axhline(ds, color=REF, ls='--', lw=1.2, label=f'd_s = {ds:.2f} m')
        if has(d['cbf_active']) and (d['cbf_active'] > 0).any():
            for s, e in spans(t, d['cbf_active'] > 0):
                ax.axvspan(s, e, color='#fde8cf', zorder=0)
            ax.plot([], [], lw=6, color='#fde8cf', label='CBF active')
        ax.set_title('Minimum inter-drone distance', loc='left')
        ax.legend(loc='upper right')
        ax.set_xlabel('t (s)')
        save(fig, 'min_distance.png')
    else:
        skipped.append('min_distance.png (one drone)' if len(drones) < 2 else 'min_distance.png (no data)')

    fig, ax = plt.subplots(figsize=(10, 1.2 + 0.45 * len(drones) + 2.2))
    style(ax)
    for k, ns in enumerate(drones):
        v = d[f'{ns}_vision_ok']
        y = len(drones) - 1 - k
        seen = spans(t, v > 0.5)
        lost = spans(t, v < 0.5)
        ax.broken_barh([(s, e - s) for s, e in seen], (y - 0.3, 0.6), color=col[ns])
        ax.broken_barh([(s, e - s) for s, e in lost], (y - 0.3, 0.6), color=LOST, hatch='////', ec='white')
    ax.set_yticks(range(len(drones)))
    ax.set_yticklabels(list(reversed(drones)))
    ax.plot([], [], lw=6, color=LOST, label='vision lost')
    shown = [e for e in events if e.get('drone') != 'logger']
    groups = []
    for e in shown[:60]:
        try:
            te = float(e['t'])
        except (TypeError, ValueError):
            continue
        ev, det = e['event'], e.get('detail', '')
        if ev in ('mode', 'state', 'phase') and '->' in det:
            ev = f"{ev} \u2192 {det.split('->')[-1].split()[0]}"
        who = e['drone'].replace('vf_cbf_formation', 'formation').replace('swarm_formation', 'formation')
        if groups and te - groups[-1][0] < 0.3:
            groups[-1][1].append(f'{who}: {ev}')
        else:
            groups.append((te, [f'{who}: {ev}']))
    for te, labels in groups:
        ax.axvline(te, color='#c8c8c8', lw=0.8, zorder=0)
        ax.text(te, len(drones) - 0.45, '\n'.join(labels), rotation=90, fontsize=7, color='#191919',
                va='bottom', ha='right', linespacing=1.1)
    ax.set_ylim(-0.6, len(drones) + 2.6)
    ax.set_xlim(t[0], t[-1])
    ax.set_xlabel('t (s)')
    ax.set_title(f'Vision per drone and events ({len(shown)} events{", first 60 labelled" if len(shown) > 60 else ""})',
                 loc='left')
    ax.legend(loc='lower right', bbox_to_anchor=(1.0, 1.0))
    save(fig, 'vision_timeline.png')

    if any(has(d[f'{ns}_vbat']) for ns in drones):
        fig, ax = plt.subplots(figsize=(9, 3.2))
        style(ax, 'battery (V)')
        for ns in drones:
            ax.plot(t, d[f'{ns}_vbat'], lw=2, color=col[ns], label=ns)
        ax.set_title('Battery voltage (MSP_ANALOG, ~2 Hz)', loc='left')
        ax.legend(loc='upper right', ncol=min(len(drones), 4))
        ax.set_xlabel('t (s)')
        save(fig, 'battery.png')
    else:
        skipped.append('battery.png (no battery data: sim or no MSP_ANALOG)')

    if any(has(d[f'{ns}_rc_throttle']) for ns in drones):
        fig, axs = plt.subplots(3, 1, figsize=(9, 6), sharex=True)
        for ax, (key, lab) in zip(axs, (('rc_roll', 'roll - 1500'), ('rc_pitch', 'pitch - 1500'),
                                        ('rc_throttle', 'throttle'))):
            style(ax, lab)
            for ns in drones:
                v = d[f'{ns}_{key}']
                ax.plot(t, v - 1500 if key != 'rc_throttle' else v, lw=1.2, color=col[ns], label=ns)
        axs[0].set_title('RC effort (commands sent to the flight controller, us)', loc='left')
        axs[0].legend(loc='lower right', bbox_to_anchor=(1.0, 1.0), ncol=min(len(drones), 4))
        axs[-1].set_xlabel('t (s)')
        save(fig, 'rc_effort.png')
    else:
        skipped.append('rc_effort.png (no rc_command)')

    print(f'{out}: ' + ', '.join(wrote))
    if skipped:
        print('skipped: ' + '; '.join(skipped))
    if a.show:
        plt.show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
