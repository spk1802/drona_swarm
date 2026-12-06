#!/usr/bin/env python3
"""
gazebo_playback.py -- fly the swarm take-off in Gazebo Harmonic with the Pluto model.

Still no controller: every frame each drone is PLACED at its actual position
= planned reference + random drift (x, y, z). The mission runs live through
swarm_dynamic.Executor, so:
  * drift > 7.5 cm on any drone          -> re-plan from the actual positions
  * CAPT condition broken while re-planning (in flight: some pair would pass closer
    than 2R_eff) -> error message, SCP without stopping to a spread-out formation
    along each drone's original CAPT direction, then CAPT again
Gazebo only renders. Plugins/sensors/collisions are stripped from a copy of the model.

Run it (Gazebo must already be running, NOT paused):
    terminal 1:  gz sim -v 4 -r <your world.sdf>
    terminal 2:  python3 gazebo_playback.py
                 (uses pluto_world and your Pluto model by default, see DEFAULT_WORLD / DEFAULT_MODEL)
Commands at the prompt:
    s / start        take off (after a flight: back to the ground and fly the same run again)
    r                restart with a NEW random layout
    r same_seed      restart with the same layout (also: r same, rs)
    r <number>       restart with that seed
    q                quit
    n                toggle noise on/off  (add -n to any command to toggle first: s -n)
    w                toggle the sine wave after the formation on/off
    l                toggle landing straight down at the end on/off
Options: --wave --land --no-noise --noise 0.03 --tau 2 --thr 0.075 --speed 0.5
         --keep-world-drone (keep the Pluto that pluto_world itself spawns in the centre)
         --n --seed --delta --Z --spawn  (same meaning as in swarm_line_sim.py)
         --remove (delete the spawned models and exit)
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from collections import Counter
from dataclasses import replace

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import swarm_dynamic as sd  # noqa: E402
import swarm_line_sim as sls  # noqa: E402,F401

DEFAULT_WORLD = "pluto_world"
DEFAULT_MODEL = "/ws/src/drona_swarm/world_setup/drona_models/pluto_drone/model.sdf"

PREFIX = "swarm_"
WORK_DIR = "/tmp/swarm_playback"


def find_pluto_sdf(user_path: str | None) -> str:
    if user_path:
        if not os.path.isfile(user_path):
            sys.exit(f"--model {user_path} not found")
        return user_path
    if os.environ.get("PLUTO_SDF") and os.path.isfile(os.environ["PLUTO_SDF"]):
        return os.environ["PLUTO_SDF"]
    if os.path.isfile(DEFAULT_MODEL):
        return DEFAULT_MODEL
    print(f"  {DEFAULT_MODEL} not found, searching /ws/src ...")
    cands = sorted(glob.glob("/ws/src/**/pluto_drone/model.sdf", recursive=True))
    if not cands:
        sys.exit("Could not find pluto_drone/model.sdf under /ws/src. Pass --model <path>.")
    if len(cands) > 1:
        print("  Several Pluto models found, using the first (pass --model to choose):")
        for c in cands:
            print("    ", c)
    return cands[0]


def make_kinematic_sdf(src: str, out_dir: str) -> str:
    tree = ET.parse(src)
    root = tree.getroot()
    model = root.find("model")
    if model is None:
        sys.exit(f"{src} has no <model> at the top level.")
    src_dir = os.path.dirname(os.path.abspath(src))
    removed = Counter()

    def strip(parent):
        for child in list(parent):
            if child.tag in ("plugin", "sensor", "collision"):
                parent.remove(child)
                removed[child.tag] += 1
            else:
                strip(child)

    strip(model)
    for link in model.iter("link"):
        g = link.find("gravity")
        if g is None:
            g = ET.SubElement(link, "gravity")
        g.text = "false"
    st = model.find("static")
    if st is not None:
        st.text = "false"
    n_abs = 0
    for uri in root.iter("uri"):
        t = (uri.text or "").strip()
        if t and "://" not in t and not t.startswith("/"):
            uri.text = "file://" + os.path.normpath(os.path.join(src_dir, t))
            n_abs += 1
    model.set("name", "pluto_kinematic")

    os.makedirs(out_dir, exist_ok=True)
    out = os.path.join(out_dir, "model.sdf")
    tree.write(out, xml_declaration=True, encoding="utf-8")
    print(f"  Kinematic copy: {out}")
    print(f"    removed {removed['plugin']} plugin(s), {removed['sensor']} sensor(s), "
          f"{removed['collision']} collision(s); gravity off; {n_abs} relative mesh path(s) made absolute")
    if any("model://" in (u.text or "") for u in root.iter("uri")):
        print("    note: meshes use model:// URIs -> Gazebo must have the folder that CONTAINS "
              "pluto_drone/ on GZ_SIM_RESOURCE_PATH (it does if the drone already shows up in your world)")
    return out


def make_marker_sdf(out_dir: str, radius: float) -> str:
    sdf = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="goal_marker">
    <static>true</static>
    <link name="link">
      <visual name="v">
        <geometry><sphere><radius>{radius}</radius></sphere></geometry>
        <material>
          <ambient>0 0.8 0 0.5</ambient><diffuse>0 0.8 0 0.5</diffuse>
        </material>
        <transparency>0.5</transparency>
      </visual>
    </link>
  </model>
</sdf>
"""
    out = os.path.join(out_dir, "goal_marker.sdf")
    with open(out, "w") as f:
        f.write(sdf)
    return out


def _fmt_pose(name, p):
    return (f'name: "{name}" position {{x: {p[0]:.5f} y: {p[1]:.5f} z: {p[2]:.5f}}} '
            f'orientation {{w: 1}}')


class Gz:
    def __init__(self, world: str | None):
        self.services = self._list_services()
        worlds = sorted(set(re.findall(r"^/world/([^/\s]+)/create$", self.services, re.M)))
        if not worlds:
            sys.exit("No /world/<name>/create service found. Is `gz sim -r <world>` running, and does the "
                     "world include the gz-sim-user-commands-system plugin?")
        if world is None:
            world = DEFAULT_WORLD if DEFAULT_WORLD in worlds else worlds[0]
        elif world not in worlds:
            sys.exit(f"World '{world}' not found. Running world(s): {worlds}")
        self.w = world
        self.has_vector = f"/world/{world}/set_pose_vector" in self.services
        print(f"  Connected to world '{world}'. set_pose_vector: "
              f"{'yes' if self.has_vector else 'no (falling back to one set_pose per drone)'}")

        self.py = False
        try:
            from gz.transport13 import Node
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.entity_factory_pb2 import EntityFactory
            from gz.msgs10.entity_pb2 import Entity
            from gz.msgs10.pose_pb2 import Pose
            from gz.msgs10.pose_v_pb2 import Pose_V
            self.node = Node()
            self.M = dict(Boolean=Boolean, EntityFactory=EntityFactory, Entity=Entity, Pose=Pose, Pose_V=Pose_V)
            self.py = True
            print("  Using gz-transport Python bindings (fast).")
        except ImportError:
            print("  gz Python bindings not found -> using the `gz service` CLI (slower, ~10-20 fps).\n"
                  "  For smoother playback: sudo apt install python3-gz-transport13 python3-gz-msgs10")

    @staticmethod
    def _list_services():
        try:
            r = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, timeout=15)
        except FileNotFoundError:
            sys.exit("`gz` command not found. Run this inside the container where Gazebo is installed.")
        return r.stdout

    def _cli(self, svc, reqtype, req, timeout_ms=3000):
        r = subprocess.run(["gz", "service", "-s", f"/world/{self.w}/{svc}",
                            "--reqtype", reqtype, "--reptype", "gz.msgs.Boolean",
                            "--timeout", str(timeout_ms), "--req", req],
                           capture_output=True, text=True, timeout=timeout_ms / 1000 + 5)
        return "data: true" in r.stdout, (r.stdout + r.stderr).strip()

    def _py(self, svc, req, reqtype, timeout_ms=3000):
        ok, rep = self.node.request(f"/world/{self.w}/{svc}", req, reqtype,
                                    self.M["Boolean"], timeout_ms)
        return bool(ok and rep.data), ""

    def spawn(self, name, sdf_file, p):
        if self.py:
            req = self.M["EntityFactory"]()
            req.sdf_filename = sdf_file
            req.name = name
            req.allow_renaming = False
            req.pose.position.x, req.pose.position.y, req.pose.position.z = map(float, p)
            req.pose.orientation.w = 1.0
            return self._py("create", req, self.M["EntityFactory"], 5000)
        return self._cli("create", "gz.msgs.EntityFactory",
                         f'sdf_filename: "{sdf_file}" name: "{name}" allow_renaming: false '
                         f'pose {{position {{x: {p[0]} y: {p[1]} z: {p[2]}}} orientation {{w: 1}}}}', 5000)

    def remove(self, name):
        if self.py:
            req = self.M["Entity"]()
            req.name = name
            req.type = self.M["Entity"].MODEL
            return self._py("remove", req, self.M["Entity"])
        return self._cli("remove", "gz.msgs.Entity", f'name: "{name}" type: MODEL')

    def set_poses(self, names, P):
        if self.has_vector:
            if self.py:
                req = self.M["Pose_V"]()
                for n, p in zip(names, P):
                    ps = req.pose.add()
                    ps.name = n
                    ps.position.x, ps.position.y, ps.position.z = map(float, p)
                    ps.orientation.w = 1.0
                return self._py("set_pose_vector", req, self.M["Pose_V"], 1000)
            body = " ".join("pose {" + _fmt_pose(n, p) + "}" for n, p in zip(names, P))
            return self._cli("set_pose_vector", "gz.msgs.Pose_V", body, 1000)
        ok = True
        for n, p in zip(names, P):
            if self.py:
                req = self.M["Pose"]()
                req.name = n
                req.position.x, req.position.y, req.position.z = map(float, p)
                req.orientation.w = 1.0
                ok &= self._py("set_pose", req, self.M["Pose"], 1000)[0]
            else:
                ok &= self._cli("set_pose", "gz.msgs.Pose", _fmt_pose(n, p), 1000)[0]
        return ok, ""

    def models(self):
        r = subprocess.run(["gz", "model", "--list"], capture_output=True, text=True, timeout=15)
        return re.findall(r"-\s*(\S+)", r.stdout)


def make_config(args, seed, noise_on, wave_on=False, land_on=False):
    """noise_on=False -> no drift, no re-planning, and no extra staging margin,
    i.e. exactly the original fixed plan. wave_on -> sine wave once the formation is reached; land_on -> land straight down at the end."""
    cfg = sd.DynConfig(save_gif=False, seed=seed, wave=wave_on, land=land_on)
    for k, field in [("n", "n_drones"), ("delta", "delta"), ("spawn", "spawn_half_size"),
                     ("tau", "noise_tau"), ("thr", "drift_threshold"), ("formation", "formation"), ("radius", "circle_radius")]:
        if getattr(args, k) is not None:
            cfg = replace(cfg, **{field: getattr(args, k)})
    if args.Z is not None:
        cfg = replace(cfg, line_center=(cfg.line_center[0], cfg.line_center[1], args.Z))
    if noise_on and args.noise != 0:
        if args.noise is not None:
            cfg = replace(cfg, noise_std=args.noise)
    else:
        cfg = replace(cfg, noise_std=0.0, spacing_margin=0.0)
    return cfg


HELP = """
  Commands:
    s / start        take off (after a flight: back to the ground and fly the same run again)
    r                restart with a NEW random layout
    r same_seed      restart with the same layout (also: r same, rs)
    r <number>       restart with that seed, e.g.  r 601681
    n                toggle noise on/off   (also: n on, n off)
    w                toggle the sine wave after the formation on/off   (also: w on, w off)
    l                toggle landing straight down at the end on/off   (also: l on, l off)
    q                quit
  Add -n to any command to toggle the noise first, e.g.  s -n   or   r same_seed -n
  Noise OFF = the original fixed plan, no re-planning.
  The noise follows the seed, so the same seed replays exactly the same drift and re-plans.
"""


def fly(gz, names, ex, args):
    """Run the executor in real time and stream the ACTUAL (noisy) positions to Gazebo."""
    cfg = ex.cfg
    zoff = np.array([0.0, 0.0, args.z_offset])
    print(f"  Flying at {args.speed}x (Ctrl+C to abort)")
    frame = 1.0 / args.rate
    last = time.perf_counter()
    sent = fails = 0
    try:
        while not ex.done:
            now = time.perf_counter()
            adv = min(now - last, 2 * frame) * args.speed
            last = now
            for _ in range(max(1, int(round(adv / cfg.dt)))):
                ex.step()
                if ex.done:
                    break
            ok, _ = gz.set_poses(names, ex.x + zoff)
            sent += 1
            fails += (not ok)
            time.sleep(max(0.0, frame - (time.perf_counter() - now)))
    except KeyboardInterrupt:
        print("\n  Aborted mid-flight (drones frozen where they were).")
        return False
    s = ex.stats
    sep = min_air_sep(ex)
    print(f"  Mission time {ex.t:.1f} s | drift re-plans {s['drift_replans']} | CAPT violations "
          f"{s['capt_violations']} | recovery formations {s['recoveries']} | closest airborne pair "
          f"{sep * 100:.1f} cm (contact = {2 * cfg.R_phys * 100:.1f})")
    if fails:
        print(f"  {fails}/{sent} pose updates failed: is the simulation paused? (press play / start with -r)")
    return True


def min_air_sep(ex):
    return ex.min_air_sep


def remove_world_drones(gz, keep):
    """Remove Pluto drones that the WORLD file itself includes (e.g. the one in the
    middle of pluto_world). Only for this Gazebo session; world.sdf is not changed."""
    extra = [m for m in gz.models()
             if "pluto" in m.lower() and not m.startswith(PREFIX) and not m.startswith("goal_")]
    if not extra:
        return
    if keep:
        print(f"  Keeping the world's own drone(s): {extra}")
        return
    for m in extra:
        ok, msg = gz.remove(m)
        print(f"  Removed the world's own drone '{m}'" + ("" if ok else f" (FAILED: {msg})"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--world", help=f"world name (default: {DEFAULT_WORLD})")
    ap.add_argument("--model", help=f"Pluto model.sdf (default: {DEFAULT_MODEL})")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed factor")
    ap.add_argument("--rate", type=float, default=30.0, help="max pose updates per second")
    ap.add_argument("--z-offset", type=float, default=0.0,
                    help="added to every z, if the model's origin is not at the bottom of the drone")
    ap.add_argument("--no-markers", action="store_true")
    ap.add_argument("--keep-world-drone", action="store_true",
                    help="don't remove the Pluto that the world file itself spawns in the centre")
    ap.add_argument("--remove", action="store_true", help="remove previously spawned models and exit")
    ap.add_argument("--n", type=int); ap.add_argument("--seed", type=int)
    ap.add_argument("--delta", type=float); ap.add_argument("--Z", type=float)
    ap.add_argument("--spawn", type=float)
    ap.add_argument("--formation", choices=["line", "circle"], help="final formation (default line)")
    ap.add_argument("--radius", type=float, help="circle radius [m] (default: neighbours delta apart)")
    ap.add_argument("--noise", type=float, help="drift std per axis [m] when noise is on (default 0.03)")
    ap.add_argument("--no-noise", action="store_true", help="start with noise OFF (toggle with n)")
    ap.add_argument("--wave", action="store_true", help="sine wave once the formation is reached (toggle with w)")
    ap.add_argument("--land", action="store_true", help="land straight down at the end (toggle with l)")
    ap.add_argument("--tau", type=float, help="drift correlation time [s]")
    ap.add_argument("--thr", type=float, help="re-plan threshold [m] (default 0.075)")
    args = ap.parse_args()
    os.makedirs(WORK_DIR, exist_ok=True)

    print("[1/4] Connecting to Gazebo")
    gz = Gz(args.world)
    existing = [m for m in gz.models() if m.startswith(PREFIX) or m.startswith("goal_")]
    for m in existing:
        gz.remove(m)
    if existing:
        print(f"  Removed {len(existing)} model(s) from a previous run.")
    remove_world_drones(gz, args.keep_world_drone)
    time.sleep(0.5)
    if args.remove:
        return

    noise_on = not args.no_noise and (args.noise is None or args.noise > 0)
    wave_on = args.wave
    land_on = args.land

    def new_executor(seed):
        return sd.Executor(make_config(args, seed, noise_on, wave_on, land_on), log=print)

    print("[2/4] Planning")
    ex = new_executor(args.seed)
    seed = ex.seed
    zoff = np.array([0.0, 0.0, args.z_offset])

    print("[3/4] Spawning")
    sdf = make_kinematic_sdf(find_pluto_sdf(args.model), WORK_DIR)
    names = [f"{PREFIX}{i}" for i in range(len(ex.x))]
    for n, p in zip(names, ex.x + zoff):
        ok, msg = gz.spawn(n, sdf, p)
        if not ok:
            sys.exit(f"  Spawning {n} failed: {msg}")
    print(f"  Spawned {len(names)} Pluto drones.")
    if not args.no_markers:
        msdf = make_marker_sdf(WORK_DIR, 0.03)
        for k, g in enumerate(ex.info["goals"]):
            gz.spawn(f"goal_{k}", msdf, g + zoff)
    time.sleep(0.5)
    gz.set_poses(names, ex.x + zoff)

    print("[4/4] Ready. The drones are on the ground in Gazebo.")
    print(HELP)
    flown = False

    def set_noise(state):
        nonlocal noise_on, ex, flown
        if state == noise_on:
            print(f"  Noise is already {'ON' if noise_on else 'OFF'}.")
            return
        noise_on = state
        print(f"  Noise {'ON' if noise_on else 'OFF (original fixed plan, no re-planning)'}.")
        ex = new_executor(seed)
        gz.set_poses(names, ex.x + zoff)
        flown = False

    def set_wave(state):
        nonlocal wave_on, ex, flown
        if state == wave_on:
            print(f"  Sine wave is already {'ON' if wave_on else 'OFF'}.")
            return
        wave_on = state
        print(f"  Sine wave after the formation {'ON' if wave_on else 'OFF'}.")
        ex = new_executor(seed)
        gz.set_poses(names, ex.x + zoff)
        flown = False

    def set_land(state):
        nonlocal land_on, ex, flown
        if state == land_on:
            print(f"  Landing is already {'ON' if land_on else 'OFF'}.")
            return
        land_on = state
        print(f"  Landing at the end {'ON' if land_on else 'OFF'}.")
        ex = new_executor(seed)
        gz.set_poses(names, ex.x + zoff)
        flown = False

    while True:
        try:
            raw = input(f"  [seed {seed}, {'flown' if flown else 'on the ground'}, "
                        f"noise {'ON' if noise_on else 'OFF'}, wave {'ON' if wave_on else 'OFF'}, "
                        f"land {'ON' if land_on else 'OFF'}] > ")
        except (EOFError, KeyboardInterrupt):
            print()
            break
        parts = raw.strip().lower().split()
        if not parts:
            continue
        flags = [p for p in parts if p.startswith("-")]
        words = [p for p in parts if not p.startswith("-")]
        bad = [f for f in flags if f not in ("-n", "--noise")]
        if bad:
            print(f"  Unknown option {bad[0]}. The only option is -n (toggle noise).")
            continue
        if flags:
            set_noise(not noise_on)
        if not words:
            continue
        cmd, rest = words[0], words[1:]

        if cmd in ("q", "quit", "exit"):
            break

        elif cmd in ("n", "noise"):
            if rest and rest[0] in ("on", "1"):
                set_noise(True)
            elif rest and rest[0] in ("off", "0"):
                set_noise(False)
            else:
                set_noise(not noise_on)

        elif cmd in ("w", "wave"):
            if rest and rest[0] in ("on", "1"):
                set_wave(True)
            elif rest and rest[0] in ("off", "0"):
                set_wave(False)
            else:
                set_wave(not wave_on)

        elif cmd in ("l", "land"):
            if rest and rest[0] in ("on", "1"):
                set_land(True)
            elif rest and rest[0] in ("off", "0"):
                set_land(False)
            else:
                set_land(not land_on)

        elif cmd in ("s", "start", "go", "g"):
            if flown:
                ex = new_executor(seed)
                gz.set_poses(names, ex.x + zoff)
                time.sleep(0.5)
            fly(gz, names, ex, args)
            flown = True

        elif cmd in ("r", "restart", "rs"):
            if cmd == "rs" or (rest and rest[0] in ("same_seed", "same", "s")):
                new_seed = seed
            elif rest:
                try:
                    new_seed = int(rest[0])
                except ValueError:
                    print(f"  '{rest[0]}' is not a seed. Use: r | r same_seed | r <number>")
                    continue
            else:
                new_seed = None
            print("  Re-planning...")
            ex = new_executor(new_seed)
            seed = ex.seed
            gz.set_poses(names, ex.x + zoff)
            flown = False
            print("  Drones back on the ground. Type 's' to take off.")

        elif cmd in ("h", "help", "?"):
            print(HELP)
        else:
            print(f"  Unknown command '{raw.strip()}'. Type h for help.")

    print("  Models stay in the world. Remove them with:  python3 gazebo_playback.py --remove")


if __name__ == "__main__":
    main()
