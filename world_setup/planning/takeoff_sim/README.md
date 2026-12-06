# Swarm take-off to a line formation: CAPT + SCP with live re-planning

N drones start at random points on the ground and must end in a formation at
height **Z**, without colliding. The formation is either a **straight line**
with gap **δ** between neighbours, or a **horizontal circle** whose neighbours
are δ apart (or with a radius you choose). The
mission combines two planners:

- **CAPT**: Concurrent Assignment and Planning of Trajectories (Turpin, Michael & Kumar, IJRR 2014). Straight lines with one shared time scaling. Collision-free is *guaranteed*, but only when starts and goals are spaced far enough apart.
- **SCP**: Sequential Convex Programming (Augugliaro, Schoellig & D'Andrea, IROS 2012). A sequence of quadratic programs with linearised separation constraints. Handles crowded situations, but is a local method with no guarantee.

On top of the planned mission there is a **dynamic layer**. Drones drift
randomly in x, y and z. When a drone drifts more than 7.5 cm from where it
should be, the current part of the mission is re-planned from the actual
positions. If CAPT's safety condition breaks in flight, the swarm switches to
SCP *without stopping* and returns to CAPT once the condition holds again.

Everything can be run on its own (plots and animation) or played in
**Gazebo Harmonic** with a Pluto quadrotor model.

> **No flight controller yet.** Drones are *placed* at their position every
> frame (kinematic playback): planned reference + drift. Gazebo only renders.
> The reference trajectories are what a position controller would track later.

---

## Files

| File | Role | Needs |
|---|---|---|
| `swarm_line_sim.py` | **Planner.** Spawn, CAPT check, choice of drones to lift first, SCP, CAPT, verification, plots. Also runs standalone. | none |
| `swarm_dynamic.py` | **Live mission executor.** Drift noise, re-planning on drift, CAPT-violation recovery, optional sine wave after the formation (`WaveLeg`) and landing straight down. Runs standalone, offline. | `swarm_line_sim.py` |
| `gazebo_playback.py` | **Gazebo front end (terminal).** Spawns Pluto models, interactive commands, streams positions in real time. | both files above |
| `swarm_gui.py` | **Gazebo front end (window).** The same, with buttons, live status, colour-coded messages and a live top/side view. | all three files above |
| `live_3d.py` | **Live 3-D view without Gazebo.** A rotatable matplotlib window. Keys: space pause, r replay, n new layout, c line/circle, t noise, w sine wave, p trails, +/- speed, q quit. | `swarm_line_sim.py`, `swarm_dynamic.py` |
| `plot_paths.py` | **Path plots.** Runs a mission offline and saves/shows 3-D, top and side paths plus each drone's drift over time. | `swarm_line_sim.py`, `swarm_dynamic.py` |

Keep all the files in the same folder.

---

## Installation

Python 3.10+.

```bash
pip install numpy scipy matplotlib cvxpy pillow
```

`cvxpy` brings the **Clarabel** (default) and **OSQP** QP solvers. For smoother
Gazebo playback, optionally install the gz Python bindings
(`sudo apt install python3-gz-transport13 python3-gz-msgs10`). Without them the
`gz service` command line is used, which is slower (about 10–20 fps instead of
about 30).

---

## How the mission is planned

Two radii are used throughout:

| Symbol | Default | Meaning |
|---|---|---|
| `R_phys` | 7.5 cm | half the 15 cm drone diagonal; covers the frame at any yaw |
| `R_eff` | 15.5 cm | `R_phys + e_track (5 cm) + e_loc (3 cm)` |
| `2·R_eff` | 31 cm | required separation between any two drones |
| `2√2·R_eff` | 43.8 cm | CAPT's spacing rule for starts and goals |

1. **Spawn.** N drones are placed at random on the ground with at least 7 cm of clear space between any parts of two drones. That is 22 cm centre to centre.
2. **Choose a case on the ground** (CAPT paper's rule, `2√2·R_eff`):
   - **δ < 2√2·R_eff:** the line is too dense for CAPT, so **SCP plans the whole way** from the ground to the line.
   - **Every ground pair ≥ 2√2·R_eff:** **CAPT straight from the ground** to the line.
   - **Otherwise, staged take-off:**
     - **Find conflicts.** Build a conflict graph with an edge between every pair closer than `2√2·R_eff`. The drones to lift first are a *minimum vertex cover*: the smallest set touching every conflict. It is found exactly for up to 18 involved drones, and greedily above that.
     - **Pick staging spots.** Free spots at 20 cm height, at least `2√2·R_eff` (+ 7.5 cm margin when noise is on) from every grounded drone and from each other. Drones are matched to spots with the Hungarian algorithm.
     - **P1, SCP:** lift those drones and move them to their spots. Grounded drones count as vertical cylinders, so a lifted drone never flies over one. If SCP finds no plan to the spots chosen with the noise margin, the live executor (`swarm_dynamic.py`) tries the spots without the margin, and if that also fails it switches to SCP the whole way. Both steps are logged as `ERROR` lines.
     - **P2, vertical lift:** the rest go straight up to 20 cm.
     - **P3, CAPT:** everyone flies from the staging layout to the line.
3. **Verify.** Every plan is checked on a 0.01 s grid, and the closest pair is reported.

SCP details:

- The first guess comes from a solve without collision constraints, or from the remainder of the old plan when re-planning.
- Acceleration, velocity and jerk are limited per axis, and SCP runs at most 15 rounds.
- If the problem is infeasible, the duration is increased. If a pair gets too close between time steps, the time step is halved.
- Pairs that spawned closer than `2·R_eff` are only required not to get closer at first. The requirement then rises smoothly to `2·R_eff`, so they separate right after take-off.

---

## The dynamic layer (`swarm_dynamic.py`)

### Noise model

Each airborne drone's actual position is `reference + drift`. The drift is a
slowly wandering random offset in x, y and z (an Ornstein–Uhlenbeck process).
It has a long-run spread of `noise_std` = 3 cm per axis and changes over about
`noise_tau` = 2 s. Drones on the ground do not drift. The noise is seeded from
the layout seed, so **the same seed replays exactly the same drift and the same
re-plans**.

### Re-planning rule

When any airborne drone is more than **7.5 cm** (`drift_threshold`) from its
reference, the current part of the mission is re-planned from the **actual**
positions, and the drift resets to zero:

| Current part | Re-plan |
|---|---|
| SCP (P1, recovery, or SCP the whole way) | SCP again from the current positions **and velocities**, same goals, keeping the time that was left |
| CAPT, condition still OK | CAPT again, same goals, **speed carried over** so the motion stays smooth |
| CAPT, condition **broken** | error message, then SCP **without stopping** (starting from the current velocity) to a *recovery formation*, then CAPT again |
| Vertical lift (P2), condition broken | SCP to the same targets, without stopping |

Carrying the speed over keeps CAPT's guarantee. The proof only needs the shared
time scaling to run steadily from 0 to 1; it does not need the drones to start
from rest.

### The CAPT condition

- **On the ground** (choosing the case): the paper's rule. All starts and goals are at least `2√2·R_eff` apart.
- **In flight** (any drone above 2 cm): every pair must stay at least **`2·R_eff`** apart **along the straight CAPT paths** from where the drones are now to their slots. Checking only current positions would miss two drones that are far apart now but heading for a crossing. This in-flight rule is much less strict than `2√2·R`, so violations are rare.

### Recovery formation

Every drone keeps its **original CAPT direction** (from the first CAPT plan of
that phase). The script searches for the smallest common fraction β of the
remaining distance such that moving every drone β further along its direction
gives a layout where the in-flight CAPT condition holds, with a 7.5 cm margin
if possible. SCP flies the swarm there, then CAPT finishes the job. If no such
layout exists, or after 6 recoveries in one phase, SCP flies the rest of the
way to the line.

When SCP re-plans in flight, two drones that are already moving towards each
other are allowed to close by their braking distance (closing speed² / 2·a_max,
never closer than contact + 1 cm) before they must start separating. Without
this, such a re-plan can be impossible to solve. If SCP still cannot find a
plan from the moving state, the drones hover for 0.3 s (`brake_time`) and
re-plan from rest. This is a safety net; it did not trigger in the final tests.

### Example log

```
t=  4.82s  >> P3 CAPT: staging -> line  (5.8 s)
t=  6.25s  ERROR  CAPT condition broken mid-flight: drones 5 and 6 would pass 30.6 cm apart
                  < 2R_eff = 31.0 cm. Re-planning with SCP without stopping.
t=  6.25s  Recovery layout: every drone 80% further along its CAPT direction. SCP there, then CAPT.
t=  6.25s  >> Recovery SCP: spread along CAPT directions  (6.2 s)
t= 13.24s  >> P3 CAPT: staging -> line  (1.5 s)
```

### Sine wave after the formation (optional)

With `wave = True` (`--wave` on the command line, the GUI checkbox, key `w` in
`live_3d.py`, command `w` in `gazebo_playback.py`), the drones do a travelling sine
wave once the formation (line or circle) is reached, then settle back on their slots:

```
z_i(t) = Z + A · env(t) · sin(2π t / period − 2π s_i / wavelength)
```

`s_i` is drone i's position along the line, or its arc position around the circle,
so each drone is a little behind its neighbour in phase and the crest travels down
the line or round the ring. Defaults: `A` = 25 cm, period 4 s, 3 cycles. Wavelength:
`N·δ` for the line (one full sine across it); one full wave around the circle. For
the circle, a given `wave_wavelength` is rounded to a whole number of waves around
the ring, so the wave joins up with no jump.
`env(t)` ramps the amplitude smoothly from 0 to 1 over 2 s and back to 0 at the
end, so the wave starts and ends at rest.

- **Safety:** drones move only vertically, so neighbours are never closer than δ
  horizontally (one chord δ on the circle). The whole reference is still checked against `2·R_eff` before it
  starts; if it fails, the wave is skipped with an ERROR.
- **Limits:** the amplitude is reduced if it would take a drone below `wave_min_z`
  (30 cm) or out of the arena. The period is stretched if `A·ω`, `A·ω²` or `A·ω³`
  would exceed `v_max`, `a_max` or `j_max` (15% kept for the ramps).
- **Drift:** same rule as the other phases. Past `drift_threshold`, the wave is
  re-planned from the actual positions, keeping its phase and timing. The gap
  between actual and reference fades out over `wave_settle` (1 s).

The wave lasts `2·wave_ramp + wave_cycles·wave_period` = 2·2 + 3·4 = **16 s** with
the defaults, for the line and the circle alike (longer if the period is stretched).

### Landing at the end (optional)

With `land = True` (`--land`, the GUI's **Land** button, key `l` in `live_3d.py`,
command `l` in `gazebo_playback.py`), the drones descend **straight down** after the
formation (and after the wave, if it is on) and land on the ground directly below
their slots, so the formation stays level on the way down. The take-off's case rule
picks the planner:

- ground spots ≥ `2√2·R_eff` (43.8 cm) apart → **CAPT**, straight vertical lines
  (the default 50 cm gap gives this; about 4 s);
- closer (e.g. `--delta 0.35`) → **SCP** to the ground spots.

Drift re-plans, CAPT violations and recoveries work exactly as in the take-off. In an
SCP landing re-plan, a drone that drifted low while descending gets its sink rate
capped to `0.9·√(2·a_max·z)`, so it can still stop above the floor (without this the
re-plan could be infeasible and fall back to BRAKE).

---

## GUI (`swarm_gui.py`)

```bash
python3 swarm_gui.py               # Gazebo running in terminal 1, as below
python3 swarm_gui.py --no-gazebo   # plan and watch in the window only
```

- **Settings:** final formation (Line / Circle), number of drones, gap, height Z, circle radius (blank = automatic), seed (blank = random), noise on/off, sine wave after the formation on/off and landing at the end on/off (both on by default; `--no-wave` / `--no-land` start with them off), playback speed. The three settings are green/red ON/OFF buttons. Changing the formation, noise, wave or landing re-plans the same layout immediately; the other fields apply on the next plan.
- **Buttons:** Take off, Abort (freezes the drones where they are), New random layout, Same layout (re-plan), Plan with seed, Reset to ground, Connect to Gazebo.
- **Status:** Gazebo connection, state, seed, formation, case, what is running *now* (CAPT green, SCP red, WAVE blue), mission time, drift re-plans, CAPT violations, recoveries, closest pair (now and minimum), largest drift.
- **Messages:** everything the terminal version printed. Errors are red, re-plans orange, new phases blue, and the case and result green.
- **Live view:** top (x-y) and side (x-z) views that zoom to the swarm. Orange drones are the ones lifted first; green rings are the formation slots.

If Gazebo isn't running when the window opens, it runs in window-only mode. Start Gazebo and press **Connect to Gazebo**. The window needs tkinter; in the ROS Docker image install it with `sudo apt install python3-tk`. Run `xhost +local:docker` on the host if the window doesn't appear.

## Running in Gazebo (terminal version)

### One-time setup

1. At the top of `gazebo_playback.py`, set your world name and model path:
   ```python
   DEFAULT_WORLD = "pluto_world"
   DEFAULT_MODEL = "/ws/src/drona_swarm/world_setup/drona_models/pluto_drone/model.sdf"
   ```
   `--world` and `--model` override these.
2. The world needs the **UserCommands** system, which allows spawning and moving models:
   ```xml
   <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
   ```
3. If the model uses `model://` mesh URIs, the folder *containing* `pluto_drone/` must be on `GZ_SIM_RESOURCE_PATH` before Gazebo starts.

### Run

```bash
# terminal 1
source /ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=/ws/src/drona_swarm/world_setup/drona_models:$GZ_SIM_RESOURCE_PATH
gz sim -v 4 -r /ws/src/drona_swarm/world_setup/drona_models/pluto_drone/world.sdf

# terminal 2 (same folder as the three .py files)
python3 gazebo_playback.py
```

`-r` starts the simulation running. If it is paused, pose updates are ignored.

In Docker, open a second terminal with `docker compose exec dev bash` from the
compose folder. Run `xhost +local:docker` once on the host if the Gazebo window
does not appear.

### Commands at the prompt

The prompt shows the current state, e.g. `[seed 4, on the ground, noise ON] >`.

| Command | Effect |
|---|---|
| `s` / `start` | take off; after a flight, back to the ground and fly the same run again |
| `r` | new random layout |
| `r same_seed` (or `r same`, `rs`) | same layout again |
| `r <number>` | layout with that seed |
| `n` | toggle noise; `n on` / `n off` set it explicitly |
| `w` | toggle the sine wave after the formation; `w on` / `w off` set it explicitly |
| `l` | toggle landing straight down at the end; `l on` / `l off` set it explicitly |
| `-n` added to any command | toggle noise first, e.g. `s -n`, `r same_seed -n` |
| `h` | help |
| `q` | quit (models stay in Gazebo) |

**Noise OFF** gives the original fixed plan: no drift, no re-planning, and no
extra staging margin.

### Options

| Option | Meaning |
|---|---|
| `--no-noise` | start with noise off |
| `--wave` | start with the sine wave after the formation on |
| `--land` | start with landing at the end on |
| `--noise 0.03` | drift size per axis [m] when noise is on |
| `--tau 2` | drift correlation time [s] |
| `--thr 0.075` | re-plan threshold [m] |
| `--speed 0.5` | slow motion |
| `--z-offset` | raise every drone, if the model's origin isn't at its bottom |
| `--no-markers` | hide the green goal spheres |
| `--keep-world-drone` | keep a Pluto that the world file itself includes |
| `--remove` | delete the spawned models and exit |
| `--n --seed --delta --Z --spawn` | number of drones, layout seed, gap [m], formation height [m], spawn half-size [m] |
| `--formation line\|circle`, `--radius` | final formation, circle radius [m] (default: neighbours δ apart) |

### What the script does to the model and world

- **Model copy.** It writes a copy of `model.sdf` to `/tmp/swarm_playback/` with `<plugin>`, `<sensor>` and `<collision>` removed (N copies with the same motor plugins would fight over the same topics), gravity off, and absolute mesh paths. Your original model is not changed.
- **World drone.** A Pluto that the world itself spawns (any model with "pluto" in its name that isn't `swarm_*`) is removed for the session. The world file is not changed.
- **Model pool (GUI).** Changing a setting never deletes models. `swarm_gui.py` spawns drones and goal markers only when N grows past anything it has spawned before, and parks spare ones 5 m below the ground. Deleting and re-creating models on every change made Gazebo lag and could crash its renderer (`Ogre::InvalidStateException`).
- **Pose updates.** All poses are sent in one `/world/<world>/set_pose_vector` call per frame.
- **Re-plan stalls.** While an SCP re-plan is being solved (about 0.5 s for 8 drones), simulated time waits instead of jumping, so the drones pause briefly rather than teleport.

---

## Running without Gazebo

```bash
# dynamic mission (noise + re-planning), offline
python3 swarm_dynamic.py                 # random layout
python3 swarm_dynamic.py --seed 4        # specific layout (noise follows the seed)
python3 swarm_dynamic.py --noise 0       # no noise, no re-planning, no extra margin (the fixed plan)
python3 swarm_dynamic.py --show          # also open a live animation window
python3 swarm_dynamic.py --wave          # sine wave at the end (line or circle)
python3 swarm_dynamic.py --wave --land   # ... then land straight down
#   options: --n --seed --delta --Z --spawn --noise --tau --thr --wave --no-gif

# live rotatable 3-D view / path plots
python3 live_3d.py --seed 103 --formation circle
python3 plot_paths.py --seed 103                # saves swarm_paths.png (--no-show: file only)
python3 live_3d.py --wave                       # with the sine wave (or press w), --land to land (or press l); plot_paths.py takes both too

# static planner only
python3 swarm_line_sim.py --seed 4
python3 swarm_line_sim.py --delta 0.35   # forces "SCP the whole way"
#   options: --n --seed --delta --Z --spawn --sway --no-gif --show --quiet
```

`swarm_line_sim.py` also reports a "with sway" check by default, using a random
wobble the size of `e_track`. `--sway 0` turns it off.

| Output | Content |
|---|---|
| `swarm_sim_dyn_layout.png` | top view: conflicts, drones lifted first, staging spots |
| `swarm_sim_dyn_separation.png` | closest pair over time and largest drift; grey = drift re-plans, red = CAPT violations |
| `swarm_sim_dyn_anim.gif` | animation (actual positions, planned paths faint) |
| `swarm_sim_dyn_traj.npz` | `t`, `actual`, `reference` (time × drone × xyz), phases, seed |
| `swarm_sim_*.png/.gif/.npz` | the same for the static planner |

---

## Configuration

All defaults are in `Config` (`swarm_line_sim.py`) and `DynConfig`
(`swarm_dynamic.py`, which extends `Config`).

**Mission and safety**

| Field | Default | Meaning |
|---|---|---|
| `n_drones` | 8 | number of drones |
| `seed` | `None` | `None` gives a new random layout each run (the seed is printed) |
| `drone_diagonal` | 0.15 m | tip-to-tip size; `R_phys` is half of it |
| `e_track`, `e_loc` | 0.05, 0.03 m | margins added to `R_phys` to get `R_eff` |
| `spawn_min_gap` | 0.07 m | clear gap between drone bodies at spawn |
| `spawn_half_size` | 1.0 m | spawn square half-size |
| `arena_min`, `arena_max` | ±2.5 m, z 0–2.5 m | flight volume |
| `formation` | `"line"` | `"line"` or `"circle"` |
| `line_center`, `line_dir` | (0, 0, 1), x-axis | centre of the formation (its z is Z) and the line's orientation |
| `delta` | 0.5 m | gap between neighbours (line), or neighbour chord (circle) |
| `circle_radius` | `None` | circle radius; `None` gives the radius whose neighbours are δ apart (0.65 m for 8 drones) |
| `staging_height` | 0.20 m | intermediate height |
| `v_max`, `a_max`, `j_max` | 0.5, 1.0, 5.0 | per-axis limits (m/s, m/s², m/s³) |
| `scp_h` | 0.1 s | SCP time step for new plans |
| `scp_solver` | `"CLARABEL"` | QP solver (`"OSQP"` also works; Clarabel was about 5× faster here) |

**Dynamic layer**

| Field | Default | Meaning |
|---|---|---|
| `noise_std` | 0.03 m | drift spread per axis |
| `noise_tau` | 2.0 s | how slowly the drift wanders |
| `drift_threshold` | 0.075 m | re-plan when any drone is further than this from its reference |
| `spacing_margin` | 0.075 m | extra spacing for staging and recovery layouts; set to 0 whenever noise is off (also `--noise 0`) |
| `violation_pause` | 0 s | hover before recovering from a CAPT violation (0 = keep flying) |
| `brake_time` | 0.3 s | hover if an in-flight SCP re-plan fails |
| `max_recoveries` | 6 | per CAPT phase, then SCP the rest of the way |
| `scp_replan_h` | 0.2 s | coarser SCP step for in-flight re-plans (about 2× faster) |
| `wave` | `False` | sine wave once the formation (line or circle) is reached |
| `wave_amplitude` | 0.25 m | peak height above / below Z |
| `wave_period` | 4.0 s | one up-down cycle of a drone (stretched if it breaks the motion limits) |
| `wave_wavelength` | `None` | crest-to-crest distance; `None` gives `N·δ` (line) or one wave around (circle); the circle rounds it to a whole number of waves |
| `wave_cycles` | 3 | full-amplitude periods |
| `wave_ramp` | 2.0 s | amplitude ramp up at the start and down at the end |
| `wave_settle` | 1.0 s | fade-out of the actual-vs-reference gap at the start and after a re-plan |
| `wave_min_z` | 0.30 m | lowest point the wave may reach |
| `land` | `False` | land straight down below the slots at the end (CAPT, or SCP if the spots are < 2√2·R_eff apart) |

The formation must fit in the arena. A line needs `(N − 1)·δ` below about
4.85 m with the default arena; a circle needs a diameter below that.

---

## Test results

Across 50 noisy line missions with the current code (seeds 1–40 with the
default settings, plus seeds 1–10 with `--delta 0.35`, the dense "SCP the whole
way" case):

- Every mission finished, with no failures and no BRAKE or PAUSE legs.
- The closest airborne pair was **23.5 cm**, against 15 cm for contact and 31 cm for `2·R_eff`.
- CAPT violations under the in-flight `2·R` rule were rare: 1 in 40 runs, recovered without stopping.
- In 2 of the 40 layouts (seeds 19 and 36), SCP found no P1 plan to the staging spots chosen with the noise margin. The fallback to the spots without the margin worked in both.

The same 50 missions with `--formation circle` (radius 0.65 m with the default
gap, about 0.46 m with `--delta 0.35`):

- Every mission finished, with no failures and no BRAKE or PAUSE legs.
- The closest airborne pair was **23.2 cm** (23.7 cm with the default gap).
- There were no CAPT violations in flight.
- Seeds 19 and 36 used the staging fallback again: the staging spots depend only on where the drones spawn, not on the formation.
- Noise off matches the fixed plan (seed 4: 8.21 s vs 8.20 s).

Both batches together: 100 noisy missions, none closer than 23.2 cm, against
15 cm for contact.
- Noise off matches the fixed plan from `swarm_line_sim.py` (seed 4: 9.10 s vs 9.08 s, the difference being the 0.01 s step).

---

## Limitations

- **No controller or vehicle dynamics.** The drift is a stand-in for tracking error. Connecting a position controller (e.g. to the Pluto flight controller) is the next step.
- **The margins do not fully cover the allowed drift.** Drift up to 7.5 cm is allowed, but `R_eff` only budgets `e_track` = 5 cm for it. Raise `e_track` to 0.075 for consistent margins (this makes every spacing larger).
- **Point/sphere model, no downwash.**
- **Centralised.** One process plans for all drones. CAPT also assumes they stay synchronised.
- **SCP is local.** It has no guarantee. It retries with more time and finer steps, then raises `SCPFailure`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| `No /world/<name>/create service found` | Gazebo isn't running, or the world lacks the UserCommands plugin |
| Drones don't move | Simulation paused: press play, or start with `-r` |
| Drones invisible | Mesh path not resolved: check `GZ_SIM_RESOURCE_PATH` and Gazebo's terminal output |
| `ModuleNotFoundError: swarm_dynamic` | The three `.py` files must be in the same folder |
| `Unknown projection '3d'` (ROS Docker) | apt and pip matplotlib are mixed: use a venv, or `sudo pip3 uninstall matplotlib`. The scripts fall back to a 2-D animation anyway. |
| `XDG_RUNTIME_DIR not set` | Harmless Qt warning; `export XDG_RUNTIME_DIR=/tmp/runtime-$USER` |

## References

- M. Turpin, N. Michael, V. Kumar, *CAPT: Concurrent assignment and planning of trajectories for multiple robots*, IJRR 33(1), 2014.
- F. Augugliaro, A. P. Schoellig, R. D'Andrea, *Generation of collision-free trajectories for a quadrocopter fleet: A sequential convex programming approach*, IROS 2012.
