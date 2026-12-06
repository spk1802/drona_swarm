#!/usr/bin/env python3
import csv, math, os, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

COL = {'pluto_5': '#257de0', 'pluto_2': '#f47230', 'pluto_7': '#00b894', 'pluto_4': '#f2a600'}
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'
PH_COL = {'LIFT': '#f4f4f4', 'ASSEMBLE': '#ebebeb', 'HOLD': '#f4f4f4', 'TASK': '#e2e2e2', 'POST': '#f4f4f4', 'DONE': '#f4f4f4'}
PH_NAME = {'LIFT': 'lift', 'ASSEMBLE': 'assembly', 'HOLD': 'hold', 'TASK': 'wave', 'POST': 'post', 'DONE': 'done'}
plt.rcParams.update({'font.size': 9, 'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'xtick.color': INK2,
                     'ytick.color': INK2, 'axes.titlecolor': INK, 'axes.grid': True, 'grid.color': GRID,
                     'grid.linewidth': 0.6, 'axes.spines.top': False, 'axes.spines.right': False,
                     'legend.frameon': False, 'figure.dpi': 150, 'savefig.dpi': 150})


def f(r, k):
    v = r.get(k)
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def load(d):
    R = list(csv.DictReader(open(os.path.join(d, 'run.csv'))))
    ns = [n for n in COL if n + '_mode' in R[0]]
    i0 = next(i for i, r in enumerate(R) if any(r[n + '_mode'] not in ('WAIT_LOCK', '', 'IDLE') for n in ns))
    R = R[max(0, i0 - 25):]
    t0 = f(R[0], 't')
    T = [f(r, 't') - t0 for r in R]
    return R, ns, T


def phase_bands(ax, R, T, label=False):
    spans, cur, start = [], None, 0
    for i, r in enumerate(R):
        p = r.get('phase') or ''
        if p != cur:
            if cur in PH_COL: spans.append((cur, T[start], T[i - 1]))
            cur, start = p, i
    if cur in PH_COL: spans.append((cur, T[start], T[-1]))
    for p, a, b in spans:
        ax.axvspan(a, b, color=PH_COL[p], lw=0, zorder=0)
        if label and b - a > 2.5:
            ax.text((a + b) / 2, 1.01, PH_NAME[p], transform=ax.get_xaxis_transform(), ha='center', va='bottom',
                    color=INK2, fontsize=8)
    return spans


def flying(r, n):
    return r[n + '_mode'] in ('TAKEOFF', 'HOLD')


def main(d, title, out):
    os.makedirs(out, exist_ok=True)
    R, ns, T = load(d)
    fl = [T[i] for i, r in enumerate(R) if any(flying(r, n) for n in ns)]
    tend = fl[-1] + 1.0

    fig, ax = plt.subplots(figsize=(6.4, 6.0))
    for n in ns:
        P = [(f(r, n + '_est_x'), f(r, n + '_est_y')) for r in R if flying(r, n)]
        Q = [(f(r, n + '_ref_x'), f(r, n + '_ref_y')) for r in R if flying(r, n)]
        ax.plot([p[1] for p in Q], [p[0] for p in Q], color=COL[n], lw=1.0, ls=(0, (3, 2)), alpha=0.9)
        ax.plot([p[1] for p in P], [p[0] for p in P], color=COL[n], lw=1.6, label=n)
        if P:
            ax.plot(P[0][1], P[0][0], 'o', ms=8, mfc='white', mec=COL[n], mew=2)
            ax.annotate(n, (P[0][1], P[0][0]), xytext=(8, 8), textcoords='offset points', color=INK, fontsize=8)
    ax.set_aspect('equal')
    ax.invert_xaxis()
    ax.set_xlabel('arena y (m)  (+y = image left)')
    ax.set_ylabel('arena x (m)  (+x = image top)')
    ax.set_title(f'{title}: top view, estimate (solid) and reference (dashed)', fontsize=10, loc='left')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.12), ncol=4, fontsize=8)
    ax.text(0.0, -0.22, 'Open circle = take-off point.', transform=ax.transAxes, color=INK2, fontsize=8)
    fig.savefig(os.path.join(out, '1_top_view.png'), bbox_inches='tight'); plt.close(fig)

    fig, axs = plt.subplots(len(ns), 1, figsize=(9, 1.9 * len(ns) + 0.6), sharex=True)
    for k, (ax, n) in enumerate(zip(axs, ns)):
        phase_bands(ax, R, T, label=(k == 0))
        z = [f(r, n + '_est_z') if flying(r, n) else math.nan for r in R]
        zr = [f(r, n + '_ref_z') if flying(r, n) else math.nan for r in R]
        ax.plot(T, zr, color=INK2, lw=1.0, ls=(0, (3, 2)), label='reference')
        ax.plot(T, z, color=COL[n], lw=1.6, label='estimate')
        ax.set_ylabel(f'{n}\nheight (m)')
        if k == 0: ax.legend(loc='lower right', ncol=2, fontsize=8)
    axs[-1].set_xlabel('time since first take-off command (s)')
    axs[0].set_title(f'{title}: height, estimate vs reference', fontsize=10, loc='left', pad=14)
    axs[-1].set_xlim(0, tend)
    fig.tight_layout(); fig.savefig(os.path.join(out, '2_height.png')); plt.close(fig)

    fig, axs = plt.subplots(2, 1, figsize=(9, 5.4), sharex=True)
    for ax in axs: phase_bands(ax, R, T, label=(ax is axs[0]))
    for n in ns:
        exy = [100 * math.hypot(f(r, n + '_est_x') - f(r, n + '_ref_x'), f(r, n + '_est_y') - f(r, n + '_ref_y'))
               if flying(r, n) else math.nan for r in R]
        ez = [100 * (f(r, n + '_est_z') - f(r, n + '_ref_z')) if flying(r, n) else math.nan for r in R]
        axs[0].plot(T, exy, color=COL[n], lw=1.2, label=n)
        axs[1].plot(T, ez, color=COL[n], lw=1.2, label=n)
    axs[0].set_ylabel('horizontal error (cm)')
    axs[1].set_ylabel('height error (cm)')
    axs[1].axhline(0, color=INK2, lw=0.8)
    axs[1].set_xlabel('time since first take-off command (s)')
    axs[0].legend(loc='upper right', ncol=4, fontsize=8)
    axs[0].set_title(f'{title}: position error (estimate minus reference)', fontsize=10, loc='left', pad=14)
    axs[1].set_xlim(0, tend)
    fig.tight_layout(); fig.savefig(os.path.join(out, '3_errors.png')); plt.close(fig)

    fig, ax = plt.subplots(figsize=(9, 3.2))
    phase_bands(ax, R, T, label=True)
    D = []
    for r in R:
        live = ns if all(flying(r, n) for n in ns) else []
        best = math.inf
        for i, a in enumerate(live):
            for b in live[i + 1:]:
                best = min(best, math.hypot(f(r, a + '_est_x') - f(r, b + '_est_x'), f(r, a + '_est_y') - f(r, b + '_est_y')))
        D.append(100 * best if best < math.inf else math.nan)
    ax.plot(T, D, color=COL[ns[0]], lw=1.6)
    ax.axhline(35.2, color='#dc3c3d', lw=1.0, ls=(0, (4, 2)))
    ax.text(tend, 35.2, 'keep-out 35.2 cm ', va='bottom', ha='right', color=INK, fontsize=8)
    ax.axhline(23.2, color='#dc3c3d', lw=1.0)
    ax.text(tend, 23.2, 'contact 23.2 cm ', va='bottom', ha='right', color=INK, fontsize=8)
    ax.set_ylim(0, max(x for x in D if not math.isnan(x)) * 1.1)
    ax.set_ylabel('closest pair, horizontal (cm)')
    ax.set_xlabel('time since first take-off command (s)')
    ax.set_title(f'{title}: closest distance between any two drones (all airborne)', fontsize=10, loc='left', pad=14)
    ax.set_xlim(0, tend)
    fig.tight_layout(); fig.savefig(os.path.join(out, '4_separation.png')); plt.close(fig)

    phases = [p for p in ('LIFT', 'ASSEMBLE', 'HOLD', 'TASK') if any(r.get('phase') == p for r in R)]
    fig, axs = plt.subplots(1, 2, figsize=(9, 3.4), sharey=False)
    w = 0.8 / len(ns)
    rows = []
    for ax, comp in zip(axs, ('xy', 'z')):
        for j, n in enumerate(ns):
            vals = []
            for p in phases:
                E = []
                for r in R:
                    if r.get('phase') != p or not flying(r, n): continue
                    if comp == 'xy':
                        e = math.hypot(f(r, n + '_est_x') - f(r, n + '_ref_x'), f(r, n + '_est_y') - f(r, n + '_ref_y'))
                    else:
                        e = f(r, n + '_est_z') - f(r, n + '_ref_z')
                    if not math.isnan(e): E.append(e)
                v = 100 * math.sqrt(sum(e * e for e in E) / len(E)) if E else 0.0
                vals.append(v); rows.append((comp, n, p, v))
            xs = [i + (j - (len(ns) - 1) / 2) * w for i in range(len(phases))]
            ax.bar(xs, vals, width=w * 0.9, color=COL[n], label=n, edgecolor='white', linewidth=1)
        ax.set_xticks(range(len(phases)), [PH_NAME[p] for p in phases])
        ax.set_ylabel(f'{"horizontal" if comp == "xy" else "height"} error rms (cm)')
        ax.grid(axis='x', visible=False)
    axs[0].legend(ncol=2, fontsize=8, loc='upper right')
    fig.suptitle(f'{title}: rms position error per phase', fontsize=10, x=0.01, ha='left')
    fig.tight_layout(); fig.savefig(os.path.join(out, '5_rms_per_phase.png')); plt.close(fig)
    with open(os.path.join(out, 'rms_per_phase.csv'), 'w') as fh:
        fh.write('component,drone,phase,rms_cm\n')
        for comp, n, p, v in rows: fh.write(f'{comp},{n},{PH_NAME[p]},{v:.2f}\n')
    print(out, sorted(os.listdir(out)))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3])
