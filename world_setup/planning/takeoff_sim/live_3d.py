#!/usr/bin/env python3
"""
live_3d.py -- watch the swarm take-off live in a 3-D window you can rotate and zoom.

    python3 live_3d.py                        # random layout, line, noise on
    python3 live_3d.py --seed 103 --formation circle
    python3 live_3d.py --no-noise --speed 0.5
    python3 live_3d.py --wave                 # sine wave once the formation is reached
    python3 live_3d.py --wave --land          # ... then land straight down

Mouse: left-drag rotates, right-drag zooms (matplotlib 3-D window), works while it flies.
Keys (click the window first):
    space   pause / resume
    r       replay the same layout from the ground
    n       new random layout
    c       switch line <-> circle (same layout)
    t       noise on / off (same layout)
    w       sine wave after the formation on / off (same layout)
    l       landing at the end on / off (same layout)
    p       show / hide the trails
    + / -   faster / slower
    q       quit

Drones: orange = lifted first, blue = the rest. Green rings = formation slots.
Trails show where each drone actually flew. The text box shows the current phase
(CAPT green, SCP red), time, re-plans, CAPT violations, closest pair, and the latest messages.

Needs swarm_line_sim.py and swarm_dynamic.py in the same folder.
"""

import argparse
import os
import sys
from collections import deque
from dataclasses import replace

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import swarm_dynamic as sd  # noqa: E402
import swarm_line_sim as sls  # noqa: E402

import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.animation import FuncAnimation  # noqa: E402


class Live3D:
    FPS = 25

    def __init__(self, args):
        self.args = args
        self.speed = args.speed
        self.paused = False
        self.trails_on = True
        self.formation = args.formation
        self.noise = not args.no_noise
        self.wave = args.wave
        self.land = args.land
        self.msgs = deque(maxlen=7)

        try:
            self.fig = plt.figure(figsize=(12, 8))
            self.ax = self.fig.add_subplot(111, projection="3d")
        except (ValueError, KeyError):
            sys.exit("This matplotlib install has no 3-D support (Axes3D). Fix: use a venv, or "
                     "'sudo pip3 uninstall matplotlib' to fall back to apt's copy.")
        self.fig.subplots_adjust(left=0.0, right=0.72, top=0.95, bottom=0.03)
        self.info = self.fig.text(0.73, 0.93, "", va="top", family="monospace", fontsize=9)
        self.log = self.fig.text(0.73, 0.45, "", va="top", family="monospace", fontsize=8, color="#333",
                                 wrap=True)
        self.fig.text(0.73, 0.04, "space pause   r replay   n new layout\nc line/circle   t noise   w wave\nl land   p trails   "
                                  "+/- speed   q quit\nleft-drag rotate, right-drag zoom",
                      fontsize=8, color="#777", family="monospace")
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)
        self.new_mission(args.seed)

    def make_cfg(self, seed):
        a = self.args
        cfg = sd.DynConfig(save_gif=False, seed=seed, formation=self.formation, wave=self.wave,
                           land=self.land)
        for k, f in [("n", "n_drones"), ("delta", "delta"), ("radius", "circle_radius"),
                     ("spawn", "spawn_half_size")]:
            if getattr(a, k) is not None:
                cfg = replace(cfg, **{f: getattr(a, k)})
        if a.Z is not None:
            cfg = replace(cfg, line_center=(cfg.line_center[0], cfg.line_center[1], a.Z))
        if not self.noise:
            cfg = replace(cfg, noise_std=0.0, spacing_margin=0.0)
        return cfg

    def logline(self, s):
        print(s)
        s = s.strip()
        if s:
            self.msgs.append(s.replace("  ", " ")[:220])

    def new_mission(self, seed):
        try:
            self.ex = sd.Executor(self.make_cfg(seed), log=self.logline)
        except ValueError as e:
            self.logline(f"ERROR {e}")
            return
        self.trail = [[p.copy()] for p in self.ex.x]
        self.build_scene()

    def build_scene(self):
        ax, ex = self.ax, self.ex
        ax.cla()
        cfg = ex.cfg
        starts, goals = ex.x, ex.info["goals"]
        pts = np.vstack([starts, goals])
        half = max(0.8, np.abs(pts[:, :2]).max() + 0.3)
        ztop = max(1.0, goals[:, 2].max() + 0.3 + (ex.cfg.wave_amplitude if ex.cfg.wave else 0.0))
        ax.set_xlim(-half, half)
        ax.set_ylim(-half, half)
        ax.set_zlim(0, ztop)
        try:
            ax.set_box_aspect((2 * half, 2 * half, 1.5 * ztop))
        except AttributeError:
            pass
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.set_zlabel("z [m]")
        g = np.array([[-half, -half, 0], [half, -half, 0], [half, half, 0], [-half, half, 0], [-half, -half, 0]])
        ax.plot(*g.T, color="#bbb", lw=0.8)
        ax.scatter(*goals.T, s=140, facecolors="none", edgecolors="green", linewidths=1.5, depthshade=False)
        lift = set(ex.info["lift_idx"])
        self.colors = ["#e67e22" if i in lift else "#2e86c1" for i in range(len(starts))]
        self.dots = ax.scatter(*starts.T, s=70, c=self.colors, depthshade=False, edgecolors="k", linewidths=0.4)
        self.lines = [ax.plot([], [], [], color=c, lw=1.2, alpha=0.8)[0] for c in self.colors]
        self.labels = [ax.text(*p, f" {i}", fontsize=8) for i, p in enumerate(starts)]
        self.ax.set_title(f"Seed {ex.seed} | {cfg.formation}"
                          + (f" (r = {sls.circle_radius(cfg):.2f} m)" if cfg.formation == "circle" else "")
                          + f" | {ex.info['case']}", fontsize=10)

    def update(self, _):
        ex = self.ex
        if not self.paused and not ex.done:
            steps = max(1, int(round(self.speed / (self.FPS * ex.cfg.dt))))
            for _ in range(steps):
                ex.step()
                if ex.done:
                    break
            for i, p in enumerate(ex.x):
                self.trail[i].append(p.copy())
        X = ex.x
        self.dots._offsets3d = (X[:, 0], X[:, 1], X[:, 2])
        for i, ln in enumerate(self.lines):
            if self.trails_on:
                tr = np.array(self.trail[i])
                ln.set_data_3d(tr[:, 0], tr[:, 1], tr[:, 2])
            else:
                ln.set_data_3d([], [], [])
            self.labels[i].set_position((X[i, 0], X[i, 1]))
            self.labels[i].set_3d_properties(X[i, 2], None)

        cfg, s = ex.cfg, ex.stats
        phase = ex.leg.name if (ex.leg is not None and not ex.done) else ("done" if ex.done else "-")
        up = X[:, 2] > 0.05
        cur = "-"
        if up.any():
            D = sls.pair_dists(X)
            iu = np.triu_indices(len(X), 1)
            m = up[iu[0]] | up[iu[1]]
            if m.any():
                cur = f"{D[iu][m].min() * 100:.1f} cm"
        drift = np.linalg.norm(ex.d, axis=1).max() * 100
        names = [n for *_, n in ex.phases()]
        state = "PAUSED" if self.paused else (("LANDED" if any(n.startswith("LAND") for n in names)
                                              else "WAVE DONE" if any(n.startswith("WAVE") for n in names)
                                              else "FORMATION REACHED") if ex.done else "flying")
        mn = f"{ex.min_air_sep * 100:.1f} cm" if np.isfinite(ex.min_air_sep) else "-"
        self.info.set_text(
            f"{state}\n\n"
            f"now        {phase}\n"
            f"time       {ex.t:5.1f} s   (speed {self.speed:.2f}x)\n"
            f"noise      {'ON' if cfg.noise_std > 0 else 'OFF'}   wave {'ON' if cfg.wave else 'OFF'}   land {'ON' if cfg.land else 'OFF'}\n"
            f"re-plans   {s['drift_replans']}\n"
            f"CAPT viol. {s['capt_violations']}   recoveries {s['recoveries']}\n"
            f"closest    {cur} now, {mn} min\n"
            f"max drift  {drift:.1f} cm (re-plan at {cfg.drift_threshold * 100:.1f})")
        self.info.set_color("#c0392b" if ("SCP" in phase or "PAUSE" in phase or "BRAKE" in phase)
                            else "#1e8449" if ("CAPT" in phase or ex.done)
                            else "#1f4e9c" if "WAVE" in phase else "black")
        self.log.set_text("Messages\n" + "\n".join(self.msgs))
        return []

    def on_key(self, e):
        k = e.key
        ex = self.ex
        if k == " ":
            self.paused = not self.paused
        elif k == "r":
            self.logline(f">>> replay seed {ex.seed}")
            self.new_mission(ex.seed)
        elif k == "n":
            self.logline(">>> new random layout")
            self.new_mission(None)
        elif k == "c":
            self.formation = "circle" if self.formation == "line" else "line"
            self.logline(f">>> formation: {self.formation}")
            self.new_mission(ex.seed)
        elif k == "t":
            self.noise = not self.noise
            self.logline(f">>> noise {'ON' if self.noise else 'OFF'}")
            self.new_mission(ex.seed)
        elif k == "w":
            self.wave = not self.wave
            self.logline(f">>> sine wave {'ON' if self.wave else 'OFF'}")
            self.new_mission(ex.seed)
        elif k == "l":
            self.land = not self.land
            self.logline(f">>> landing {'ON' if self.land else 'OFF'}")
            self.new_mission(ex.seed)
        elif k == "p":
            self.trails_on = not self.trails_on
        elif k in ("+", "="):
            self.speed = min(5.0, self.speed * 1.5)
        elif k in ("-", "_"):
            self.speed = max(0.1, self.speed / 1.5)
        elif k == "q":
            plt.close(self.fig)

    def run(self):
        self.anim = FuncAnimation(self.fig, self.update, interval=1000 / self.FPS, blit=False,
                                  cache_frame_data=False)
        plt.show()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int)
    ap.add_argument("--formation", choices=["line", "circle"], default="line")
    ap.add_argument("--radius", type=float, help="circle radius [m]")
    ap.add_argument("--n", type=int, help="number of drones")
    ap.add_argument("--delta", type=float, help="gap between neighbours [m]")
    ap.add_argument("--Z", type=float, help="formation height [m]")
    ap.add_argument("--spawn", type=float, help="spawn area half-size [m]")
    ap.add_argument("--no-noise", action="store_true")
    ap.add_argument("--wave", action="store_true", help="sine wave once the formation is reached (key w)")
    ap.add_argument("--land", action="store_true", help="land straight down at the end (key l)")
    ap.add_argument("--speed", type=float, default=1.0)
    args = ap.parse_args()
    for s in ("keymap.save", "keymap.fullscreen", "keymap.pan", "keymap.zoom", "keymap.quit",
              "keymap.grid", "keymap.yscale", "keymap.xscale", "keymap.back", "keymap.forward", "keymap.home"):
        try:
            plt.rcParams[s] = []
        except KeyError:
            pass
    Live3D(args).run()


if __name__ == "__main__":
    main()
