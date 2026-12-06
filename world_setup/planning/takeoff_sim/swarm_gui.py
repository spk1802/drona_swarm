#!/usr/bin/env python3
"""
swarm_gui.py -- window to run the swarm take-off in Gazebo (instead of the terminal prompt).

  * choose the final formation: line or circle
  * drone count, gap, height, circle radius, noise on/off, sine wave on/off, landing on/off, seed, playback speed
  * buttons: new random layout / same layout / plan with seed / take off / abort / reset
  * live status: case, current phase (CAPT / SCP / ...), time, re-plans, CAPT
    violations, closest pair, largest drift
  * the full message log (the same messages the terminal version printed), colour coded
  * live top and side view of the drones

Run (Gazebo running, not paused, same as before):
    terminal 1:  gz sim -v 4 -r <world.sdf>
    terminal 2:  python3 swarm_gui.py
    python3 swarm_gui.py --no-gazebo      # plan and watch in the window only

Needs tkinter (in the ROS Docker image:  sudo apt install python3-tk) and the files
swarm_line_sim.py, swarm_dynamic.py, gazebo_playback.py in the same folder.
"""

from __future__ import annotations

import argparse
import os
import queue
import sys
import threading
import time
import traceback
from dataclasses import replace

import numpy as np

try:
    import tkinter as tk
    from tkinter import messagebox, scrolledtext, ttk
except ImportError:
    sys.exit("tkinter is missing. Install it with:  sudo apt install python3-tk")

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gazebo_playback as gp  # noqa: E402
import swarm_dynamic as sd  # noqa: E402
import swarm_line_sim as sls  # noqa: E402


class Tee:
    def __init__(self, q, orig):
        self.q, self.orig = q, orig

    def write(self, s):
        if self.orig:
            self.orig.write(s)
        if s:
            self.q.put(s)

    def flush(self):
        if self.orig:
            self.orig.flush()


class SwarmGUI:
    ARENA = 2.5

    def __init__(self, root, args):
        self.root, self.args = root, args
        self.msgq: queue.Queue = queue.Queue()
        self.tasks: queue.Queue = queue.Queue()
        sys.stdout = Tee(self.msgq, sys.__stdout__)

        self.gz = None
        self.ex = None
        self.names: list[str] = []
        self.n_markers = 0
        self.n_pool = 0
        self.busy = False
        self.flying = False
        self.flown = False
        self.stop = threading.Event()
        self.speed_live = 1.0
        self.status = {}
        self.pos = None
        self.goals = None
        self.lift_idx = []
        self._partial = ""
        self.view_half, self.view_ztop = 2.5, 1.5

        self._build_ui()
        threading.Thread(target=self._worker, daemon=True).start()
        if not args.no_gazebo:
            self._run(self._connect)
        self._run(self._plan, None, self._settings())
        self.root.after(100, self._poll)

    def _build_ui(self):
        r = self.root
        r.title("Swarm take-off: CAPT + SCP")
        r.geometry("1380x780")
        r.minsize(1200, 680)
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("Big.TButton", font=("TkDefaultFont", 11, "bold"), padding=6)
        style.configure("Head.TLabel", font=("TkDefaultFont", 10, "bold"))

        top = ttk.Frame(r, padding=8)
        top.pack(fill="both", expand=True)
        left = ttk.Frame(top)
        left.pack(side="left", fill="y")
        right = ttk.Frame(top)
        right.pack(side="left", fill="both", expand=True, padx=(10, 0))

        st = ttk.LabelFrame(left, text="Settings", padding=8)
        st.pack(fill="x")
        self.v_form = tk.StringVar(value="line")
        ttk.Label(st, text="Final formation").grid(row=0, column=0, sticky="w")
        fr = ttk.Frame(st)
        fr.grid(row=0, column=1, sticky="w")
        for txt, val in (("Line", "line"), ("Circle", "circle")):
            ttk.Radiobutton(fr, text=txt, value=val, variable=self.v_form,
                            command=self._settings_changed).pack(side="left", padx=(0, 8))

        self.v_n = tk.IntVar(value=8)
        self.v_delta = tk.DoubleVar(value=0.50)
        self.v_z = tk.DoubleVar(value=1.00)
        self.v_radius = tk.StringVar(value="")
        self.v_seed = tk.StringVar(value="")
        self.v_noise = tk.BooleanVar(value=not self.args.no_noise)
        self.v_wave = tk.BooleanVar(value=not self.args.no_wave)
        self.v_land = tk.BooleanVar(value=not self.args.no_land)
        self.v_speed = tk.DoubleVar(value=1.0)
        rows = [("Drones", ttk.Spinbox(st, from_=2, to=16, textvariable=self.v_n, width=7)),
                ("Gap between neighbours [m]", ttk.Spinbox(st, from_=0.32, to=1.5, increment=0.02,
                                                           textvariable=self.v_delta, width=7)),
                ("Height Z [m]", ttk.Spinbox(st, from_=0.3, to=2.2, increment=0.1, textvariable=self.v_z, width=7)),
                ("Circle radius [m] (blank = auto)", ttk.Entry(st, textvariable=self.v_radius, width=8)),
                ("Seed (blank = random)", ttk.Entry(st, textvariable=self.v_seed, width=8))]
        for i, (lbl, w) in enumerate(rows, start=1):
            ttk.Label(st, text=lbl).grid(row=i, column=0, sticky="w", pady=2)
            w.grid(row=i, column=1, sticky="w", pady=2)
        self.toggles = []
        for row, lbl, var in ((6, "Noise (drift + re-planning)", self.v_noise),
                              (7, "Sine wave after the formation", self.v_wave),
                              (8, "Land straight down at the end", self.v_land)):
            ttk.Label(st, text=lbl).grid(row=row, column=0, sticky="w", pady=(4, 2))
            b = tk.Checkbutton(st, variable=var, indicatoron=False, width=6, relief="raised", bd=2,
                               font=("TkDefaultFont", 9, "bold"), cursor="hand2",
                               command=lambda: (self._paint_toggles(), self._settings_changed()))
            b.grid(row=row, column=1, sticky="w", pady=(4, 2))
            self.toggles.append((b, var))
        self._paint_toggles()
        ttk.Label(st, text="Playback speed").grid(row=9, column=0, sticky="w")
        sp = ttk.Frame(st)
        sp.grid(row=9, column=1, sticky="w")
        self.lbl_speed = ttk.Label(sp, text="1.00x", width=6)
        ttk.Scale(sp, from_=0.25, to=3.0, variable=self.v_speed, length=110,
                  command=self._speed_changed).pack(side="left")
        self.lbl_speed.pack(side="left")
        ttk.Label(st, text="Formation and the ON/OFF buttons re-plan the same layout\n"
                           "at once; other fields apply on the next plan.",
                  foreground="#666").grid(row=10, column=0, columnspan=2, sticky="w", pady=(4, 0))

        bt = ttk.LabelFrame(left, text="Mission", padding=8)
        bt.pack(fill="x", pady=(8, 0))
        self.b_takeoff = ttk.Button(bt, text="▶  Take off", style="Big.TButton", command=self._takeoff)
        self.b_abort = ttk.Button(bt, text="■  Abort", style="Big.TButton", command=self._abort)
        self.b_new = ttk.Button(bt, text="New random layout", command=lambda: self._replan(None))
        self.b_same = ttk.Button(bt, text="Same layout (re-plan)", command=self._replan_same)
        self.b_seed = ttk.Button(bt, text="Plan with seed", command=self._replan_seed)
        self.b_reset = ttk.Button(bt, text="Reset to ground", command=self._reset)
        self.b_conn = ttk.Button(bt, text="Connect to Gazebo", command=lambda: self._run(self._connect))
        self.b_takeoff.grid(row=0, column=0, sticky="ew", padx=2, pady=2)
        self.b_abort.grid(row=0, column=1, sticky="ew", padx=2, pady=2)
        self.b_new.grid(row=1, column=0, sticky="ew", padx=2, pady=2)
        self.b_same.grid(row=1, column=1, sticky="ew", padx=2, pady=2)
        self.b_seed.grid(row=2, column=0, sticky="ew", padx=2, pady=2)
        self.b_reset.grid(row=2, column=1, sticky="ew", padx=2, pady=2)
        self.b_conn.grid(row=3, column=0, columnspan=2, sticky="ew", padx=2, pady=2)
        bt.columnconfigure(0, weight=1)
        bt.columnconfigure(1, weight=1)

        toprow = ttk.Frame(right)
        toprow.pack(fill="x")
        vw = ttk.LabelFrame(toprow, text="Live view", padding=6)
        vw.pack(side="left", fill="y")
        self.cv_top = tk.Canvas(vw, width=270, height=270, bg="white", highlightthickness=0)
        self.cv_side = tk.Canvas(vw, width=270, height=270, bg="white", highlightthickness=0)
        self.cv_top.pack(side="left", padx=(0, 6))
        self.cv_side.pack(side="left")
        ss = ttk.LabelFrame(toprow, text="Status", padding=8)
        ss.pack(side="left", fill="both", expand=True, padx=(8, 0))
        self.status_vars = {}
        for i, (key, lbl) in enumerate([
                ("gazebo", "Gazebo"), ("state", "State"), ("seed", "Seed"), ("formation", "Formation"),
                ("case", "Case"), ("phase", "Now"), ("time", "Mission time"), ("noise", "Noise"),
                ("replans", "Drift re-plans"), ("viol", "CAPT violations"), ("recov", "Recoveries"),
                ("closest", "Closest pair"), ("drift", "Largest drift")]):
            ttk.Label(ss, text=lbl + ":", style="Head.TLabel").grid(row=i, column=0, sticky="nw", pady=1)
            v = tk.StringVar(value="-")
            ttk.Label(ss, textvariable=v, wraplength=230, justify="left").grid(row=i, column=1, sticky="w",
                                                                              padx=(6, 0), pady=0)
            self.status_vars[key] = v
        self.lbl_phase = ss.grid_slaves(row=5, column=1)[0]


        lg = ttk.LabelFrame(right, text="Messages", padding=6)
        lg.pack(fill="both", expand=True, pady=(8, 0))
        self.log = scrolledtext.ScrolledText(lg, height=14, font=("TkFixedFont", 9), wrap="word",
                                             state="disabled")
        self.log.pack(fill="both", expand=True)
        for tag, kw in {"error": dict(foreground="#c0392b", font=("TkFixedFont", 9, "bold")),
                        "replan": dict(foreground="#d35400"),
                        "phase": dict(foreground="#1f4e9c", font=("TkFixedFont", 9, "bold")),
                        "case": dict(foreground="#1e8449", font=("TkFixedFont", 9, "bold")),
                        "dim": dict(foreground="#888")}.items():
            self.log.tag_configure(tag, **kw)
        ttk.Button(lg, text="Clear", command=self._clear_log).pack(anchor="e", pady=(4, 0))

    def _paint_toggles(self):
        for b, var in self.toggles:
            on = bool(var.get())
            col = "#27ae60" if on else "#c0392b"
            b.configure(text="ON" if on else "OFF", bg=col, activebackground=col, selectcolor=col,
                        fg="white", activeforeground="white")

    def _settings(self):
        """Read the widgets (main thread only) into a plain dict."""
        def num(var, default):
            try:
                return float(var.get())
            except (tk.TclError, ValueError):
                return default
        rad = self.v_radius.get().strip()
        try:
            radius = float(rad) if rad else None
        except ValueError:
            radius = None
        return dict(formation=self.v_form.get(), n=int(num(self.v_n, 8)), delta=num(self.v_delta, 0.5),
                    z=num(self.v_z, 1.0), radius=radius, noise=bool(self.v_noise.get()),
                    wave=bool(self.v_wave.get()), land=bool(self.v_land.get()))

    def _make_cfg(self, s, seed):
        cfg = sd.DynConfig(save_gif=False, seed=seed, formation=s["formation"], n_drones=s["n"],
                           delta=s["delta"], circle_radius=s["radius"],
                           line_center=(0.0, 0.0, s["z"]), wave=s["wave"],
                           land=s["land"])
        if not s["noise"]:
            cfg = replace(cfg, noise_std=0.0, spacing_margin=0.0)
        return cfg

    def _run(self, fn, *a):
        self.tasks.put((fn, a))

    def _worker(self):
        while True:
            fn, a = self.tasks.get()
            self.busy = True
            try:
                fn(*a)
            except SystemExit as e:
                print(f"  ERROR  {e}")
            except Exception as e:
                print(f"  ERROR  {type(e).__name__}: {e}")
                traceback.print_exc(file=sys.__stderr__)
            finally:
                self.busy = False

    def _connect(self):
        print("[Gazebo] connecting ...")
        self.gz = None
        self.status["gazebo"] = "connecting ..."
        try:
            gz = gp.Gz(self.args.world)
        except SystemExit as e:
            self.status["gazebo"] = "NOT connected (window-only mode)"
            print(f"  ERROR  {e}")
            print("  Start Gazebo (gz sim -r <world>) and press 'Connect to Gazebo'. "
                  "Until then the plan is only shown in this window.")
            return
        old = [m for m in gz.models() if m.startswith(gp.PREFIX) or m.startswith("goal_")]
        for m in old:
            gz.remove(m)
        if old:
            print(f"  Removed {len(old)} model(s) from a previous run.")
        gp.remove_world_drones(gz, self.args.keep_world_drone)
        self.sdf = gp.make_kinematic_sdf(gp.find_pluto_sdf(self.args.model), gp.WORK_DIR)
        self.msdf = gp.make_marker_sdf(gp.WORK_DIR, 0.03)
        self.gz, self.names, self.n_markers, self.n_pool = gz, [], 0, 0
        self.status["gazebo"] = f"connected to '{gz.w}'"
        if self.ex is not None:
            self._sync_models()

    def _sync_models(self):
        """Make Gazebo match the current plan: N drones on their spawn points, goal markers."""
        gz, ex = self.gz, self.ex
        if gz is None or ex is None:
            return
        z = np.array([0.0, 0.0, self.args.z_offset])
        n = len(ex.x)
        goals = [] if self.args.no_markers else list(ex.info["goals"])
        spawned = 0
        for i in range(self.n_pool, n):
            nm = f"{gp.PREFIX}{i}"
            ok, msg = gz.spawn(nm, self.sdf, ex.x[i] + z)
            if not ok:
                raise RuntimeError(f"spawning {nm} failed: {msg}")
            spawned += 1
        self.n_pool = max(self.n_pool, n)
        for k in range(self.n_markers, len(goals)):
            gz.spawn(f"goal_{k}", self.msdf, goals[k] + z)
        self.n_markers = max(self.n_markers, len(goals))
        if spawned:
            print(f"  Spawned {spawned} more Pluto drone(s) ({self.n_pool} in the pool).")
            time.sleep(0.3)
        self.names = [f"{gp.PREFIX}{i}" for i in range(n)]
        park = lambda k: np.array([0.4 * k, 0.0, -5.0])
        names = [f"{gp.PREFIX}{i}" for i in range(self.n_pool)] + [f"goal_{k}" for k in range(self.n_markers)]
        poses = ([ex.x[i] + z if i < n else park(i) for i in range(self.n_pool)]
                 + [goals[k] + z if k < len(goals) else park(k) + [0, 1, 0] for k in range(self.n_markers)])
        gz.set_poses(names, poses)
        print(f"  {n} drones on their spawn points" + (f", {len(goals)} goal markers" if goals else "")
              + (f"; {self.n_pool - n} spare drone(s) parked" if self.n_pool > n else "") + ".")

    def _plan(self, seed, s):
        print("\n" + "=" * 60)
        print(f"Planning: {s['formation']}, {s['n']} drones, gap {s['delta']:.2f} m, Z {s['z']:.2f} m, "
              f"noise {'ON' if s['noise'] else 'OFF'}" + (", sine wave" if s["wave"] else "")
              + (", land" if s["land"] else "")
              + (f", seed {seed}" if seed is not None else ""))
        try:
            ex = sd.Executor(self._make_cfg(s, seed), log=print)
        except ValueError as e:
            print(f"  ERROR  {e}")
            return
        self._adopt(ex)
        self._sync_models()
        print("  Ready on the ground. Press 'Take off'.")

    def _adopt(self, ex):
        self.ex = ex
        self.flown = False
        self.pos = ex.x.copy()
        self.goals = ex.info["goals"].copy()
        self.lift_idx = list(ex.info["lift_idx"])
        pts = np.vstack([ex.x, self.goals])
        self.view_half = max(1.0, np.abs(pts[:, :2]).max() + 0.35)
        c = ex.cfg
        self.view_ztop = max(1.0, self.goals[:, 2].max() + 0.4 + (c.wave_amplitude if c.wave else 0.0))
        form = c.formation if c.formation == "line" else f"circle, r = {sls.circle_radius(c):.2f} m"
        self.status.update(state="on the ground", seed=str(ex.seed), formation=form,
                           case=ex.info["case"], phase="-", time="0.0 s",
                           noise="ON" if c.noise_std > 0 else "OFF (fixed plan)",
                           replans="0", viol="0", recov="0", closest="-", drift="-")

    def _fly(self):
        ex = self.ex
        if ex is None:
            return
        if self.flown:
            ex = sd.Executor(ex.cfg, log=print)
            self._adopt(ex)
            if self.gz:
                self.gz.set_poses(self.names, ex.x + np.array([0, 0, self.args.z_offset]))
                time.sleep(0.4)
        print(f"\n>>> Take off (seed {ex.seed})")
        self.flying = True
        self.stop.clear()
        self.status["state"] = "flying"
        z = np.array([0.0, 0.0, self.args.z_offset])
        frame = 1.0 / self.args.rate
        last = time.perf_counter()
        cfg = ex.cfg
        try:
            while not ex.done and not self.stop.is_set():
                now = time.perf_counter()
                adv = min(now - last, 2 * frame) * self.speed_live
                last = now
                for _ in range(max(1, int(round(adv / cfg.dt)))):
                    ex.step()
                    if ex.done:
                        break
                if self.gz:
                    self.gz.set_poses(self.names, ex.x + z)
                self.pos = ex.x.copy()
                dn = np.linalg.norm(ex.d, axis=1).max()
                up = ex.x[:, 2] > 0.05
                cur = np.inf
                if up.any():
                    D = sls.pair_dists(ex.x)
                    iu = np.triu_indices(len(ex.x), 1)
                    m = up[iu[0]] | up[iu[1]]
                    cur = D[iu][m].min() if m.any() else np.inf
                s = ex.stats
                self.status.update(
                    phase=ex.leg.name if ex.leg is not None else "-", time=f"{ex.t:.1f} s",
                    replans=str(s["drift_replans"]), viol=str(s["capt_violations"]),
                    recov=str(s["recoveries"]),
                    closest=(f"{cur * 100:.1f} cm now, {ex.min_air_sep * 100:.1f} cm min"
                             if np.isfinite(cur) else "-"),
                    drift=f"{dn * 100:.1f} cm (re-plan at {cfg.drift_threshold * 100:.1f})")
                time.sleep(max(0.0, frame - (time.perf_counter() - now)))
        finally:
            self.flying = False
        if self.stop.is_set():
            self.status.update(state="aborted (frozen in place)", phase="-")
            print("  Aborted. Press 'Reset to ground' or 'Take off' to fly again.")
        else:
            names = [n for *_, n in ex.phases()]
            waved = any(n.startswith("WAVE") for n in names)
            landed = any(n.startswith("LAND") for n in names)
            done = ("Formation" + (", sine wave" if waved else "") + (" and landing" if landed else "")
                    + (" done" if (waved or landed) else " reached"))
            self.status.update(state=("landed" if landed else "formation reached, sine wave done" if waved
                                      else "formation reached"), phase="done")
            print(f"  {done} in {ex.t:.1f} s. Closest airborne pair "
                  f"{ex.min_air_sep * 100:.1f} cm (contact = {2 * cfg.R_phys * 100:.1f} cm).")
        self.flown = True

    def _reset_job(self):
        if self.ex is None:
            return
        ex = sd.Executor(self.ex.cfg, log=lambda *_: None)
        self._adopt(ex)
        if self.gz:
            self.gz.set_poses(self.names, ex.x + np.array([0, 0, self.args.z_offset]))
        print("  Drones back on the ground.")

    def _guard(self):
        if self.busy:
            messagebox.showinfo("Busy", "Wait for the current action to finish (or press Abort).")
            return False
        return True

    def _replan(self, seed):
        if self._guard():
            self._run(self._plan, seed, self._settings())

    def _replan_same(self):
        self._replan(self.ex.seed if self.ex else None)

    def _replan_seed(self):
        txt = self.v_seed.get().strip()
        if not txt:
            self._replan(None)
            return
        try:
            self._replan(int(txt))
        except ValueError:
            messagebox.showerror("Seed", f"'{txt}' is not a whole number.")

    def _settings_changed(self):
        if self.busy:
            return
        self._replan_same()

    def _takeoff(self):
        if self._guard():
            self._run(self._fly)

    def _abort(self):
        self.stop.set()

    def _reset(self):
        if self._guard():
            self._run(self._reset_job)

    def _speed_changed(self, _=None):
        self.speed_live = float(self.v_speed.get())
        self.lbl_speed.config(text=f"{self.speed_live:.2f}x")

    def _clear_log(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")

    def _poll(self):
        chunks = []
        while not self.msgq.empty():
            chunks.append(self.msgq.get_nowait())
        if chunks:
            text = self._partial + "".join(chunks)
            lines = text.split("\n")
            self._partial = lines.pop()
            self.log.configure(state="normal")
            for ln in lines:
                tag = ("error" if "ERROR" in ln else "replan" if "REPLAN" in ln else
                       "phase" if (">>" in ln or ln.startswith("Planning")) else
                       "case" if ("Case:" in ln or "ormation reached" in ln or " done in " in ln) else
                       "dim" if ln.startswith("=") else None)
                self.log.insert("end", ln + "\n", tag)
            self.log.see("end")
            self.log.configure(state="disabled")
        for k, v in list(self.status.items()):
            if k in self.status_vars:
                self.status_vars[k].set(v)
        ph = self.status.get("phase", "")
        self.lbl_phase.configure(foreground="#c0392b" if ("SCP" in ph or "PAUSE" in ph or "BRAKE" in ph)
                                 else "#1e8449" if "CAPT" in ph else "#1f4e9c" if "WAVE" in ph else "black")
        if self.args.no_gazebo:
            self.status_vars["gazebo"].set("off (--no-gazebo)")
        fly = self.flying
        for b in (self.b_takeoff, self.b_new, self.b_same, self.b_seed, self.b_reset, self.b_conn):
            b.state(["disabled"] if (self.busy or fly) else ["!disabled"])
        self.b_abort.state(["!disabled"] if fly else ["disabled"])
        if self.args.no_gazebo:
            self.b_conn.state(["disabled"])
        self._draw()
        self.root.after(80, self._poll)

    def _draw(self):
        A = self.view_half
        for cv, (ia, ib), (lo_b, hi_b), title in ((self.cv_top, (0, 1), (-A, A), "top view (x-y)"),
                                                   (self.cv_side, (0, 2), (0, self.view_ztop), "side view (x-z)")):
            cv.delete("all")
            W, H = int(cv["width"]), int(cv["height"])
            pad = 18
            sx = (W - 2 * pad) / (2 * A)
            sy = (H - 2 * pad) / (hi_b - lo_b)

            def P(a, b):
                return pad + (a + A) * sx, H - pad - (b - lo_b) * sy

            x0, y0 = P(-A, lo_b)
            x1, y1 = P(A, hi_b)
            cv.create_rectangle(x0, y1, x1, y0, outline="#ccc")
            step = 0.5 if A < 2 else 1.0
            for g in np.arange(-np.floor(A / step) * step, A + 1e-9, step):
                gx, _ = P(g, lo_b)
                cv.create_line(gx, y1, gx, y0, fill="#eeeeee")
            cv.create_text(W - pad, 8, text=f"grid {step:g} m", anchor="e", fill="#999",
                           font=("TkDefaultFont", 8))
            cv.create_text(pad, 8, text=title, anchor="w", fill="#555", font=("TkDefaultFont", 9))
            if ib == 2:
                cv.create_text(pad, H - 6, text="orange: lifted first   green ring: slot", anchor="w",
                               fill="#999", font=("TkDefaultFont", 8))
            if self.goals is not None:
                for gpt in self.goals:
                    cx, cy = P(gpt[ia], gpt[ib])
                    cv.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, outline="#27ae60", width=2)
            if self.pos is not None and self.ex is not None:
                rp = self.ex.cfg.R_phys
                for i, p in enumerate(self.pos):
                    cx, cy = P(p[ia], p[ib])
                    rr = max(6, rp * sx)
                    col = "#e67e22" if i in self.lift_idx else "#2e86c1"
                    cv.create_oval(cx - rr, cy - rr, cx + rr, cy + rr, fill=col, outline="")
                    if ia == 0 and ib == 1:
                        cv.create_text(cx, cy, text=str(i), fill="white", font=("TkDefaultFont", 7, "bold"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", help=f"Gazebo world (default {gp.DEFAULT_WORLD})")
    ap.add_argument("--model", help=f"Pluto model.sdf (default {gp.DEFAULT_MODEL})")
    ap.add_argument("--no-gazebo", action="store_true", help="don't connect to Gazebo; show the window only")
    ap.add_argument("--no-noise", action="store_true", help="start with noise off")
    ap.add_argument("--no-wave", action="store_true", help="start with the sine wave off")
    ap.add_argument("--no-land", action="store_true", help="start with the landing off")
    ap.add_argument("--no-markers", action="store_true", help="no goal markers in Gazebo")
    ap.add_argument("--keep-world-drone", action="store_true")
    ap.add_argument("--z-offset", type=float, default=0.0)
    ap.add_argument("--rate", type=float, default=30.0, help="pose updates per second")
    args = ap.parse_args()
    os.makedirs(gp.WORK_DIR, exist_ok=True)
    try:
        root = tk.Tk()
    except tk.TclError as e:
        sys.exit(f"Cannot open a window ({e}). In Docker run 'xhost +local:docker' on the host "
                 f"and make sure DISPLAY is set inside the container.")
    SwarmGUI(root, args)
    root.mainloop()


if __name__ == "__main__":
    main()
