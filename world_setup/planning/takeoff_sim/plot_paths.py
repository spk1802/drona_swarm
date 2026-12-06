#!/usr/bin/env python3
"""
plot_paths.py -- simulate the take-off in plain Python (no Gazebo) and plot every drone's path.

    python3 plot_paths.py                              # random layout, line, noise on
    python3 plot_paths.py --seed 103                   # a specific layout
    python3 plot_paths.py --formation circle
    python3 plot_paths.py --no-noise                   # the fixed plan, clean paths
    python3 plot_paths.py --wave                       # include the sine wave after the formation
    python3 plot_paths.py --wave --land                # ... and the landing
    python3 plot_paths.py --n 10 --delta 0.45 --Z 1.2
    python3 plot_paths.py --no-show                    # only save swarm_paths.png

Four panels:
  3-D paths | top view (x-y) | side view (x-z) | each drone's distance from its planned position
  o = spawn point, * = formation slot, x = drift re-plan by that drone,
  red triangles = CAPT condition broken (the two drones involved),
  small dots = where a new phase starts (CAPT / SCP / lift ...).
With noise on, the solid line is where the drone actually flew and the thin dashed
line is the reference it was following.

Needs swarm_line_sim.py and swarm_dynamic.py in the same folder.
"""

import argparse
import os
import re
import sys
from dataclasses import replace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_dynamic as sd  # noqa: E402
import swarm_line_sim as sls  # noqa: E402


def simulate(args):
    cfg = sd.DynConfig(save_gif=False, seed=args.seed)
    for k, f in [("n", "n_drones"), ("delta", "delta"), ("formation", "formation"),
                 ("radius", "circle_radius"), ("spawn", "spawn_half_size")]:
        if getattr(args, k) is not None:
            cfg = replace(cfg, **{f: getattr(args, k)})
    if args.Z is not None:
        cfg = replace(cfg, line_center=(cfg.line_center[0], cfg.line_center[1], args.Z))
    if args.no_noise:
        cfg = replace(cfg, noise_std=0.0, spacing_margin=0.0)
    if args.wave:
        cfg = replace(cfg, wave=True)
    if args.land:
        cfg = replace(cfg, land=True)
    ex, X, R = sd.run_offline(cfg, log=print)
    return ex, X, R


def plot(ex, X, R, args):
    import matplotlib
    if args.no_show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cfg = ex.cfg
    dt = cfg.dt
    t = np.arange(len(X)) * dt
    N = X.shape[1]
    cmap = plt.get_cmap("tab10" if N <= 10 else "tab20")
    col = [cmap(i % cmap.N) for i in range(N)]
    noisy = cfg.noise_std > 0
    goals = ex.info["goals"]

    def k_at(time):
        return min(int(round(time / dt)), len(X) - 1)

    replans, violations = [], []
    for et, kind, txt in ex.events:
        if kind == "replan":
            m = re.search(r"drone (\d+) drifted", txt)
            if m:
                replans.append((int(m.group(1)), k_at(et)))
        elif kind == "error":
            for i in re.findall(r"drones (\d+) and (\d+)", txt):
                violations += [(int(i[0]), k_at(et)), (int(i[1]), k_at(et))]
    phase_k = [k_at(a) for a, b, n in ex.phases()]

    fig = plt.figure(figsize=(15, 10))
    try:
        ax3 = fig.add_subplot(2, 2, 1, projection="3d")
    except (ValueError, KeyError):
        ax3 = None
    axt = fig.add_subplot(2, 2, 2)
    axs = fig.add_subplot(2, 2, 3)
    axe = fig.add_subplot(2, 2, 4)

    views = [(axt, 0, 1, "Top view (x-y)", "x [m]", "y [m]"),
             (axs, 0, 2, "Side view (x-z)", "x [m]", "z [m]")]
    for i in range(N):
        c = col[i]
        if ax3 is not None:
            ax3.plot(*X[:, i].T, color=c, lw=1.6)
            if noisy:
                ax3.plot(*R[:, i].T, color=c, lw=0.7, ls="--", alpha=0.6)
            ax3.scatter(*X[0, i], color=c, marker="o", s=40)
            ax3.scatter(*X[-1, i], color=c, marker="*", s=120)
        for ax, a, b, *_ in views:
            ax.plot(X[:, i, a], X[:, i, b], color=c, lw=1.6, label=f"drone {i}" if ax is axt else None)
            if noisy:
                ax.plot(R[:, i, a], R[:, i, b], color=c, lw=0.7, ls="--", alpha=0.6)
            ax.scatter(X[0, i, a], X[0, i, b], color=c, marker="o", s=45, zorder=3, edgecolor="k", lw=0.5)
            ax.scatter(X[-1, i, a], X[-1, i, b], color=c, marker="*", s=150, zorder=3, edgecolor="k", lw=0.5)
            ax.scatter(X[phase_k, i, a], X[phase_k, i, b], color=c, s=12, zorder=3)
            if ax is axt:
                ax.annotate(str(i), X[0, i, :2], textcoords="offset points", xytext=(5, 5), fontsize=8)
        err = np.linalg.norm(X[:, i] - R[:, i], axis=1)
        axe.plot(t, err * 100, color=c, lw=1.0, label=f"{i}")

    for ax, a, b, title, xl, yl in views:
        ax.scatter(goals[:, a], goals[:, b], facecolors="none", edgecolors="green", s=160, lw=1.5,
                   zorder=2, label="formation slots" if ax is axt else None)
        for i, k in replans:
            ax.scatter(X[k, i, a], X[k, i, b], marker="x", color="k", s=40, zorder=4)
        for i, k in violations:
            ax.scatter(X[k, i, a], X[k, i, b], marker="^", color="red", s=70, zorder=5)
        ax.set_title(title)
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.grid(alpha=0.3)
    axt.set_aspect("equal", adjustable="datalim")
    axt.legend(fontsize=7, ncol=2, loc="best")
    if ax3 is not None:
        ax3.scatter(*goals.T, facecolors="none", edgecolors="green", s=120)
        ax3.set_xlabel("x")
        ax3.set_ylabel("y")
        ax3.set_zlabel("z")
        ax3.set_title("3-D paths")

    axe.axhline(cfg.drift_threshold * 100, color="k", ls="--", lw=1, label="re-plan threshold")
    for a, b, n in ex.phases():
        axe.axvline(a, color="#bbb", lw=0.6)
    for et, kind, _ in ex.events:
        if kind == "error":
            axe.axvline(et, color="red", lw=1.2)
    axe.set_title("Distance from planned position (drift)" if noisy else
                  "Distance from planned position (0: noise off)")
    axe.set_xlabel("time [s]")
    axe.set_ylabel("cm")
    axe.grid(alpha=0.3)
    axe.legend(fontsize=7, ncol=4, loc="upper right")

    s = ex.stats
    sep = sls.separation_series(X, airborne_z=0.05).min()
    fig.suptitle(f"Seed {ex.seed} | {cfg.formation} | {ex.info['case']} | noise {'ON' if noisy else 'OFF'} | "
                 f"{ex.t:.1f} s | re-plans {s['drift_replans']}, CAPT violations {s['capt_violations']} | "
                 f"closest airborne pair {sep * 100:.1f} cm", fontsize=10)
    fig.tight_layout()
    out = args.out
    fig.savefig(out, dpi=130)
    print(f"\nSaved {out}")
    if not args.no_show:
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--formation", choices=["line", "circle"])
    ap.add_argument("--radius", type=float, help="circle radius [m]")
    ap.add_argument("--n", type=int, help="number of drones")
    ap.add_argument("--delta", type=float, help="gap between neighbours [m]")
    ap.add_argument("--Z", type=float, help="formation height [m]")
    ap.add_argument("--spawn", type=float, help="spawn area half-size [m]")
    ap.add_argument("--no-noise", action="store_true", help="fixed plan, no drift / re-planning")
    ap.add_argument("--wave", action="store_true", help="sine wave once the formation is reached")
    ap.add_argument("--land", action="store_true", help="land straight down at the end")
    ap.add_argument("--no-show", action="store_true", help="don't open a window, only save the PNG")
    ap.add_argument("--out", default="swarm_paths.png")
    args = ap.parse_args()
    ex, X, R = simulate(args)
    plot(ex, X, R, args)


if __name__ == "__main__":
    main()
