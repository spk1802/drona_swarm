# drona_swarm: drona_controller (VF + CBF, SMC, Task 1 / Task 2)

VF + CBF take-off and assembly, SMC on every drone, virtual-leader sine wave (Task 1: line, Task 2:
turning ring). Simulation in Gazebo, hardware on Pluto 1.2 drones under an overhead USB webcam (Kreo Owl, 1280x720; RealSense still selectable). Our code is in
`drona_controller/` and `pluto_swarm_bridge/`; the other folders come from `line_formation`.

**Where to run:** `[laptop]` = a normal terminal in `~/drona_ws/src/drona_swarm`. `[container]` = inside
the container:

```bash
[laptop]    docker compose up -d dev && docker compose exec dev bash
[container] cb                                   # build + source (after every git pull / edit)
```

---

## Simulation

Each launch runs the whole mission: Gazebo opens, the drones take off, assemble, fly the wave, land, and
the launch exits by itself. Don't Ctrl+C early: the reports are written at the end.

```bash
# Task 1: line + travelling wave (4 drones)
[container] ros2 launch drona_controller vf_cbf_smc.launch.py

# Task 2: turning ring + wave
[container] ros2 launch drona_controller vf_cbf_smc.launch.py task:=2

# More / fewer drones, random spawn layout
[container] ros2 launch drona_controller vf_cbf_smc.launch.py n:=6 seed:=-1

# Disturbance test: steady wind + a gust on pluto_1
[container] ros2 launch drona_controller vf_cbf_smc.launch.py wind:=true

# Fast run, no windows
[container] ros2 launch drona_controller vf_cbf_smc.launch.py gui:=false rviz:=false
```

| Argument | Default | Meaning |
|---|---|---|
| `task` | 1 | 1 = line, 2 = ring |
| `n` | 4 | number of drones |
| `seed` | 7 | spawn layout; -1 = random each run |
| `gui`, `rviz` | true | false = no Gazebo / RViz window |
| `wind` | false | true = wind + gust on pluto_1 |
| `line_z`, `delta` | 0.9, 0.6 | formation height, neighbour spacing (m) |
| `wave_amplitude`, `wave_period` | 0.25, 6.2 | wave size (m), period (s) |
| `circle_period` | 30 | Task 2: seconds per ring lap, 0 = static ring |

Results: `logs/task<1|2>_ours_vf_cbf_n<N>_<date>_<time>/` (`vf_cbf_report.txt`, `wave_report.txt`, CSV,
bag).

---

## Hardware

Drones `pluto_N` (N = the number written on each), listed in `pluto_swarm_bridge/config/drones.yaml`
(router IP, trims, WhyCode `marker_id`). Markers since 2026-12-02 (matte, 6 cm black ring): pluto_2 → ID 2,
pluto_3 → 3, pluto_4 → 4, pluto_5 → 5, pluto_7 → ID 1. Arena 285 × 175 cm, webcam ~3.3 m above the floor (calibration; tape ~3.07 m)
looking down; image top = arena edge facing the lab door.

### 1. Calibration (only when its trigger happens)

Most days nothing needs calibrating. Do a step only when its trigger has happened.

> **Webcam at 1280x720, 60 fps by default** (lens: 720p checkerboard of 2026-12-02 22:17, fx 1089.6; arena:
> 720p, marker centres, 2026-12-03).
> `arena_pnp.yaml` holds one resolution and the launches refuse a mismatch: to fly at 1080p, redo D at
> 1080p first and add `color_profile:=1920,1080,60`.


| Step | Do it when |
|---|---|
| **A. Drones on the router** | new drone, drone reflashed / reset, router changed |
| **B. Accelerometer** | new drone, after a crash, drone reads tilted while level |
| **C. Webcam check** | webcam plugged in / replugged, container restarted |
| **D. Arena** | camera moved or bumped, arena or floor markers moved |
| **E. Webcam lens** | only if the webcam's focus or zoom changed (720p and 1080p done, in git) |
| **F. Trims** | a drone drifts steadily one way in hover |

#### A. Drones on the router

The drones join the team router (Wi-Fi station mode). Switch the drones on, put the laptop on the router,
and power-cycle the drones while the script waits 60 s. The drones' own Wi-Fi passwords are in
`pluto_swarm_bridge/config/ap_passwords.yaml` (git-ignored, ask a teammate).

```bash
[laptop]    python3 pluto_swarm_bridge/pluto_swarm_bridge/pluto_wifi_setup.py --write-ips                 # all drones
[laptop]    python3 pluto_swarm_bridge/pluto_swarm_bridge/pluto_wifi_setup.py --only pluto_3 --write-ips   # one drone
# Router changed (new SSID / password): laptop on the new router first, then
[laptop]    python3 pluto_swarm_bridge/pluto_swarm_bridge/pluto_wifi_setup.py --sta ARK_WiFi --write-ips
```

#### B. Accelerometer

Put the drone on a level surface, props off, and don't touch it while this runs:

```bash
[container] ros2 run pluto_swarm_bridge pluto_check --only pluto_3 --calibrate-acc
```

#### C. Webcam check

The overhead camera is a USB webcam (Kreo Owl). It needs no driver. Plug it **directly** into a laptop USB
port (no hub or extension cable) and close any browser tab that uses a camera.

```bash
[laptop]    bash scripts/attach_video.sh                  # 1. give the container the camera (after every replug)
[container] ros2 run cam_testing webcam_find.py           # 2. must say: Webcam to be used: ... Kreo Owl
[container] ros2 launch cam_testing webcam.launch.py      # 3. start the camera (720p, 60 fps) ...
[container] ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw   # ... and look at it
```

Good: the launch prints `60.0 fps` every 5 s and the picture is clean. Bad: a constant stream of
`Corrupt JPEG data` lines, or torn / grey bands in the picture: the USB link is dropping data, so plug the
webcam into another port and run `attach_video.sh` again. Stop both with Ctrl+C before step D.

#### D. Arena

This tells the software where the camera is above the arena, from the 5 ArUco markers on the floor
(4 corners + centre). Clear the arena so **only those 5 markers** are in view, keep them still, and run
the command below. It starts the webcam by itself (don't run `webcam.launch.py` at the same time), collects
5 s from the marker **centres**, writes `cam_testing/arena_pnp.yaml` (what every flight launch reads) and stops;
press Ctrl+C after it prints `Saved`.

```bash
# The calibration (720p, 60 fps = the flight default)
[container] ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco

# Same at 30 fps (identical result; only if 60 fps gives 'Corrupt JPEG' lines)
[container] ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco color_profile:=1280,720,30

# Only to fly at 1080p (color_profile:=1920,1080,60): replaces the 720p arena_pnp.yaml
[container] ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco color_profile:=1920,1080,60
```

30 and 60 fps give the same calibration (same picture; checked at 720p on 2026-12-02), so one per
resolution is enough. The resolution must match the flight's: `arena_pnp.yaml` holds one, and the flight
launches refuse a different `color_profile` size.

A good result looks like this (720p, method 1, 2026-12-03, lens fx 1089.6; the calibration in use is 3.332 m):

```
300 frames: id 1 seen 294x @ (152,598), id 2 seen 242x @ (1056,601), id 3 seen 234x @ (1067,58), ...
RMS 0.30 px (good: < 2 px; ...)
Camera position in the arena: x 1.430  y 0.879  height 3.297 m, tilt 2.0 deg
Arena: nominal arena 2.850 x 1.750 m (9.4 x 5.7 ft): difference +0.0 x +0.0 cm
Saved /ws/src/drona_swarm/cam_testing/arena_pnp.yaml
```

- **RMS below 2 px.** A large error on one marker means its tape position or ID is wrong.
- **All 5 ids seen** (0-4) in (nearly) every frame. `missing aruco 0 should be at pixel (...)` means a marker was
  not found (covered, washed out, out of view): fix it and run again.
- **Corners in the right place in the picture:** id 1 bottom-left, id 2 bottom-right, id 3 top-right,
  id 4 top-left, id 0 in the middle.
- **Camera height about 3.3 m** with the current lens file (a tape measure gave ~3.07 m: see E).
- `Arena: ... difference +0.0 x +0.0 cm`: the marker layout matches the 285 x 175 cm arena.

The marker positions are in `cam_testing/arena_pnp_markers.yaml` (centre to centre 2.70 × 1.60 m for the
285 × 175 cm arena). If you move the markers, update that file **and** `arena_offset_x` / `arena_offset_y`
in the hw launches (minus the centre marker's position: -1.35 / -0.80 now).

#### E. Webcam lens (checkerboard)

The lens model, one file per resolution: `cam_testing/webcam_intrinsics.yaml` (1280x720, checkerboard of
2026-12-02 22:17 from line_formation: fx 1089.6, 0.27 px, zoom 0) and `cam_testing/webcam_intrinsics_1920x1080.yaml`
(1080p, derived from the 720p one: the 1080p picture is the same view x 1.4953, measured on the floor markers to
0.3 px). The earlier 720p file (fx 1275.7) put the camera at 3.97 m and read heights ~1.25x too high against the
drones' ToF; the current one gives ~3.3 m, still ~8 % above a tape measure, so a careful re-check (strong tilts)
is worth doing. The tool
writes the file for the resolution it runs at, so a 1080p run never touches the 720p file. Redo a file only if
someone changes the webcam's focus or zoom; after it, redo D at that resolution.

Use the team checkerboard: 9 x 7 squares of 24 mm (`--board 8x6` = inner corners, one less each way),
taped flat on something rigid (a different board: count its inner corners and
measure one square). Stop every other camera launch first. Hold the board still in many places and angles
(near, far, tilted, every part of the picture); each still view saves itself (`SPACE` saves, `u` undoes,
`q` finishes). About 35 views. Target RMS below 0.5 px; above 1.0 px nothing is saved.

```bash
# 0. zoom must be 0 and focus 200 (webcam_params.yaml sets both when the tool starts; it records what it reads back)
[container] v4l2-ctl -d /dev/video2 --get-ctrl zoom_absolute

# 1. 720p (the flight resolution), into a separate file first; tilt the board 30-45 deg in every direction, cover
#    the image corners, near and far, ~35 views
[container] ros2 run cam_testing webcam_checkerboard_calibrate.py --board 8x6 --square-mm 24 --color-profile 1280,720,30 \
            --out /ws/src/drona_swarm/cam_testing/webcam_intrinsics_check.yaml

# 2. accept it only if: RMS < 0.5 px, fx and fy within ~1 %, cx / cy near 640 / 360, no 'uncovered' warning. Then
[container] cp /ws/src/drona_swarm/cam_testing/webcam_intrinsics_check.yaml /ws/src/drona_swarm/cam_testing/webcam_intrinsics.yaml
#    and redo D: the camera height it prints should match a tape measure (lens to floor, ~3.07 m)

# 1080p only (optional): writes cam_testing/webcam_intrinsics_1920x1080.yaml, then D at 1920,1080
[container] ros2 run cam_testing webcam_checkerboard_calibrate.py --board 8x6 --square-mm 24 --color-profile 1920,1080,30
```

More detail: `cam_testing/WEBCAM.md`.

#### F. Trims

A drone that drifts steadily one way in hover: set `trim_roll` / `trim_pitch` on its line in `drones.yaml`
(try them first with `trim_roll:=` / `trim_pitch:=` on the launch line).

#### Camera and marker settings (for reference)

- Webcam settings (focus locked, fixed 10 ms exposure, gain): `cam_testing/webcam_params.yaml`.
- Flights run the webcam at 1280x720, 60 fps (`color_profile` default): capture to publish 20 ms instead
  of 37 ms at 30 fps, same calibration. 30 fps: add `color_profile:=1280,720,30`, e.g. if the launch
  reports fewer than ~55 fps or a stream of `Corrupt JPEG data` lines.
- 1080p: `color_profile:=1920,1080,60`, after a 1080p arena calibration (D).
- The old RealSense still works: `camera:=realsense` on `hw_whycode.launch.py` (it needs its own step D).
- Drone marker size: `circle_diameter` in `whycode-ros2/config/whycode_hw.yaml` = 0.060 (6 cm outer black
  ring). A wrong value scales every height.

### 2. Checks before every flight

In this order, **props off**:

```bash
# 1. Every drone answers on the router? (phone app closed)
[laptop]    python3 pluto_swarm_bridge/pluto_swarm_bridge/pluto_wifi_setup.py --check --write-ips

# 2. Webcam plugged in after the container started? (then check it: calibration C)
[laptop]    bash scripts/attach_video.sh

# 3. Code changed since the last build?
[container] cb

# 4. MSP link + sensors, never arms. Tilt the drone by hand: r/p follow, acc_z ~512 level, aux4_echo=1000.
[container] ros2 run pluto_swarm_bridge pluto_check --only pluto_3

# 5. Full stack on the bench, nothing arms. Move the drone by hand under the camera:
#    x grows toward the image top, y toward the image left, z when lifted. Ctrl+C when done.
[container] ros2 launch drona_controller hw_single_task1.launch.py drone:=pluto_3 mission:=false
[container] ros2 topic echo /pluto_3/state_estimate          # second terminal
```

### 3. Flights

Props on, drone on the floor near the arena centre, nose toward the image top.

```bash
# PID hover test (fly this first on a new drone / new calibration). Arms once the marker is locked.
[container] ros2 launch drona_controller hw_hold_pid.launch.py drone:=pluto_1 target_z:=0.4 hold_time:=10
[container] ros2 launch drona_controller hw_hold_pid.launch.py drone:=pluto_1          # 0.5 m, 20 s

# Task 1: take off, fly to (0, 0, 0.9 m), 3 wave cycles of ±0.25 m, hover, land
[container] ros2 launch drona_controller hw_single_task1.launch.py drone:=pluto_3

# Task 1, gentler wave
[container] ros2 launch drona_controller hw_single_task1.launch.py drone:=pluto_3 wave_amplitude:=0.15

# Task 1 with our estimator + bridge (as flown on 2026-11-28) and that day's calibration
[container] ros2 launch drona_controller hw_single_task1.launch.py drone:=pluto_3 estimator:=drona \
            pnp_calib:=/ws/src/drona_swarm/drona_controller/config/arena_pnp_2026-11-27.yaml

# Laptop on the drone's own hotspot instead of the router
[container] ros2 launch drona_controller hw_single_task1.launch.py drone:=pluto_3 host:=192.168.4.1
```

**Emergency:** Ctrl+C (the bridge lands the drone), or
`ros2 topic pub --once /pluto_3/land std_msgs/msg/Empty`.

Logs: `logs/hw_single_task1_<date>_<time>/` (`logs/flights/hold_pid_<time>/` for hw_hold_pid): `run.csv`,
`events.csv`, `meta.json` and the flight report; see [LOGGING.md](LOGGING.md).

### 4. Several drones (swarm)

`drones:=` lists the drones by full name. Each drone gets its own bridge, estimator and SMC
(config/hardware.yaml plus its `rc_*_offset` from drones.yaml), and the camera tells them apart by
WhyCode ID (`marker_id` in drones.yaml, else the number in the name; hardware IDs 1..6, unique).
Props off first (`mission:=false`), then fly. Put the drones down roughly where their slots are.

```bash
# Links: every drone's LED steady green (cycling colours = no stick commands for 200 ms: bad link)
[container] ros2 run pluto_swarm_bridge pluto_check

# REQUIRED before every flight, after every battery swap: firmware angle-loop P 70 (see "Angle-loop P 70" below).
# Runtime only (lost when the battery is unplugged). Every drone must print "angle-loop P 40 -> 70" or "already 70".
[container] ros2 run pluto_swarm_bridge pluto_pid --only pluto_2 pluto_4 pluto_5 pluto_7 --level-p 70

# Props off: marker_router should report every drone's own marker well above 60 %
[container] ros2 launch drona_controller hw_swarm_task1.launch.py drones:="pluto_2 pluto_4 pluto_5 pluto_7" mission:=false

# Hold: every drone to its own point, hold, land
[container] ros2 launch drona_controller hw_swarm_hold.launch.py drones:="pluto_4 pluto_7" targets:="0,-0.6 0,0.6"

# Task 1: line corner to corner of the arena (line_dir:=diag), spread as far as the arena and the
# camera view at the wave top allow (delta:=auto, at most 1.2 m), travelling wave, land
[container] ros2 launch drona_controller hw_swarm_task1.launch.py drones:="pluto_2 pluto_4 pluto_5 pluto_7"
[container] ros2 launch drona_controller hw_swarm_task1.launch.py drones:="pluto_4 pluto_7" slot_order:="pluto_7 pluto_4"

# Task 2: horizontal ring, 2 laps (26.2 s each) while the wave travels round it for 5 cycles, ~52 s (circle_period:=0 = static ring)
# 4 drones: r 0.50 about the centre (neighbours 71 cm apart). r 0.42 = 59 cm: the drones' 10-20 cm wander kept
# bringing pairs inside d_s and the CBF pushed them apart again and again (the ring never formed)
[container] ros2 launch drona_controller hw_swarm_task2.launch.py drones:="pluto_5 pluto_2 pluto_7 pluto_4" \
            circle_radius:=0.50 line_x:=0.0 form_tol_xy:=0.15 wave_amplitude:=0.20

# Report figures of a run (phases shaded, rms per phase): see "Results" below
[container] python3 scripts/plot_report.py logs/flights/<run> "Task 2 (ring, 4 drones)" logs/flights/<run>/plots
```

Where the settings live: for `hw_swarm_task1` / `hw_swarm_task2` and `hw_single_task1` / `hw_single_task2`
**every setting is in one file**,
`drona_controller/config/swarm.yaml` (`config:=<copy>` for another): `mission:` holds the launch defaults (formation,
wave, heights, climb limits, failsafes, camera; `common` + `task1` / `task2` for the swarm, `single_task1` /
`single_task2` for one drone), then one section per node: `stabilizer:` (SMC, lift-off, guards,
landing), `vf_cbf_formation:` (VF + CBF), `wave:`, `swarm_guard:`, `estimator:` / `bridge:` (on top of each
drone's own parameter file) and `per_drone:`. They are applied over `config/hardware.yaml` (`hw_hold_pid` and
`hw_swarm_hold` still use that file alone). Node keys the launch computes are refused with a pointer to `mission:`. A launch
argument of the same name (e.g. `form_tol_xy:=0.15`) overrides either for one run. (Before 2026-12-04 the VF + CBF
overrides `form_tol_xy`, `form_tol_z`, `vf_speed`, `carrot_reset`, `arena_margin`, `cbf_gamma*` were silently
ignored: a launch dict lands under `/**` and hardware.yaml's `/**/vf_cbf_formation` won. They now go in under the
node's own name, `hw_params.scoped()`; the startup line "formed (estimate within 15/8 cm)" shows the value used.)

Per drone (hw_swarm_task1 / hw_swarm_task2):

- **Bridge + estimator:** `pluto_swarm_bridge/config/hw_params/<drone>.yaml` (from `line_formation`, pluto1 = our
  pluto_7) when it exists, else `magis_ros_controller/config/hardware.yaml`; `hw_params_dir:=''` = the shared file
  for every drone. The estimator uses the accelerometer (`use_imu_accel: true`): the tilt model has no vertical
  acceleration, so a lift-off burst showed up late (height 33 cm behind the camera instead of 14).
- **Trims / stick offsets:** `drones.yaml` (`trim_*`, `rc_*_offset`, `marker_id`), the `line_formation` values.
- **Camera height:** `cam_z_offset:=-0.10` moves every marker 10 cm down its camera ray (the floor read +0.10 m).

Take-off (smc_stabilizer, `hardware.yaml`): the climb request ramps on the floor until the drone really climbs
(`vz >= liftoff_vz_detect` 0.15 m/s, or a full `liftoff_height` 6 cm up), then backs off by `liftoff_backoff`
0.04 m/s. 3 cm alone was floor noise: pluto_5's stick fell below its break-away and it skated into a take-off
abort. "Airborne" thresholds are heights above the take-off point (`height_up`), and a planner's lift reference is
no longer raised to an absolute 0.2 m (that kept the full climb request on after lift-off: run-away climbs).

Defaults of hw_swarm_task1 / hw_swarm_task2, and why:

| Argument | Default | |
|---|---|---|
| `wave_amplitude` | 0.30 m | period stretched to the climb limit: T = 2πA / (0.9 × 0.20) ≈ 10.5 s (0.20 m: ~7 s) |
| `max_climb` / `max_descent` | 0.20 m/s | the wave; `throttle_min:=auto` (1148) so the descent really reaches 0.20 (1275 capped it at 0.12) |
| `takeoff_climb` | 0.15 m/s | take-off and assembly only: 0.20 at take-off sent drones up at 0.9-1.2 m/s |
| `max_height` / `kill_height` | 1.45 / 2.0 m | above: that drone lands (and with it every drone) / motors cut |
| `form_tol_xy` | 0.10 m | assembly done and wave start; **0.15 for 4 drones** (they wander 10-15 cm) |
| `use_tof` | false | true: smoother height (12-01: 1 run each), not yet the default |
| `line_x` | 0.05 m | formation centre toward the image top: the longest diagonal that stays in the camera view at the wave top (webcam ~0.10 m off centre that way); 4 drones 0.74 m apart |
| `arena_size_x` / `_y` | 2.13 / 2.85 m | planning arena 2.13 m (7 ft) along the image height, 2.85 m along its width (the 2026-12-02 net is 175 × 285 cm) |

`swarm_guard`: any drone landing by itself after the take-off (run-away, lost marker, failsafe) lands every
drone and ends the mission. 4 drones, 2026-12-01: wave z 5 cm RMS, xy 8 cm (line) / 10 cm (ring).

#### Results, 2026-12-04 (4 drones: pluto_5, pluto_2, pluto_7, pluto_4)

| Run | Formed | Wave xy rms / max | Wave z rms / max | Closest pair | Figures |
|---|---|---|---|---|---|
| Task 1, line (003336) | 12.6 s | 4.2 / 10.7 cm | 4.3 / 12.1 cm | 46 cm | [docs/results/2026-12-04_task1_line](docs/results/2026-12-04_task1_line) |
| Task 2, ring r 0.50 (012850) | 20.4 s | 10.7 / 23.5 cm | 5.4 / 30.3 cm | 30 cm (assembly) | [docs/results/2026-12-04_task2_ring](docs/results/2026-12-04_task2_ring) |

Task 2 ended 28 s into the wave: pluto_4's own height sensor read 0.33 m at 1.0 m over one spot (about
(0, +0.5)), its altitude hold climbed against a full-descent stick and the run-away guard landed everyone. The
other three drones' sensors read right over the same spot.

![Task 1 height](docs/results/2026-12-04_task1_line/2_height.png)
![Task 2 top view](docs/results/2026-12-04_task2_ring/1_top_view.png)

#### Angle-loop P 70 and stiffer xy gains (2026-12-05)

> **The SMC xy gains changed: `smc_k_v` 1.6 → 2.0 and `smc_xy_k` 0.5 → 0.7** (`drona_controller/config/hardware.yaml`).
> They assume the **firmware angle-loop P is 70 on every drone**, set before each flight with `pluto_pid`.

**Why.** With 4 drones the wave xy error was 10-14 cm, against 3-5 cm for one drone. The logs ruled out the Wi-Fi
link (4-8 ms), the camera (~2 mm noise, 47-49 Hz), the calibration (errors not shared between drones) and
neighbour downwash (no dependence on spacing). Four drones stir the arena's air: each drone is pushed ~3× harder
(8-15 cm/s² vs 3-4), and the xy loop's stiffness k × k_v = 0.8 /s² turns that into ~12 cm of slow (0.1-0.2 Hz)
wander. The stiffness could not go up because each drone took 0.22-0.28 s to reach a commanded tilt. That delay
is the MagisV5 firmware's ANGLE-mode loop (`pidRewrite`: `desiredRate = errorAngle × P8[PIDLEVEL] >> 4`), whose
P is 40 (`pid_defaults.cpp`, previously 90): ~6 °/s per degree of error, a 0.16 s time constant. The 25 Hz
command rate is only ~20 ms of it.

**Angle-loop P, set at runtime.** `pluto_pid` (pluto_swarm_bridge) reads the drone's PID table (`MSP_PID`), changes
only `P8[PIDLEVEL]`, writes it back (`MSP_SET_PID`) and reads it again to check. It never writes EEPROM: the drone
is back at its stored value when the battery is unplugged. It refuses an armed drone and values outside 20-100.
Stop the flight launch first (the drone takes one TCP client).

```bash
[container] ros2 run pluto_swarm_bridge pluto_pid --only pluto_7                  # read
[container] ros2 run pluto_swarm_bridge pluto_pid --only pluto_7 --level-p 70     # set (40 = firmware default)
```

| Angle-loop P | Command → tilt delay (fitted from the logs) |
|---|---|
| 40 (firmware default) | 0.22-0.28 s |
| 55 | 0.18-0.20 s |
| 70 | 0.10-0.18 s |

No oscillation at 55 or 70 (error content above 1 Hz 0-2 %, tilt gain 0.8-1.1).

**Gains.** Tuned in `hw_plant_model` with slow gusts (0.05 m/s², which reproduces the flown 4-drone wander with the
old gains), over P 70 plants (0.10-0.18 s), P 40 plants (a drone whose P 70 was lost) and a 0.30 s + 0.10 s
stress plant. k_v 2.0 / k 0.7 (stiffness 1.4 /s²) is the stiffest pair that stays calm in all three; k_v 2.0 /
k 0.9 and 2.4 / 0.7 shake or swing (7-10° tilt, 23 cm) on the stress plant. `test_smc_hardware_gains`'s slow
plant is now the slowest drone measured on 2026-12-04 plus margin (0.32 s + 0.10 s; at 3.74 V and P 40 the drones
fitted ≤ 0.28 s + 0.05 s), no longer the 2026-11-27 drone (0.44 s + 0.40 s), where these gains would swing.

| Model, median xy | k 0.5 / k_v 1.6 | **k 0.7 / k_v 2.0** |
|---|---|---|
| Drones at P 70 | 9.6 cm | **6.5 cm** |
| A drone left at P 40 | 10.0 cm | 7.1 cm |
| Stress plant (0.30 s + 0.10 s), worst | 13.0 cm | 9.3 cm, tilt 4.3° |

**Flown, Task 2, 4 drones (pluto_7, pluto_2, pluto_4, pluto_5), ring at 0.50 m, wave A 0.20** (xy / z rms):

| Run | Angle P | k / k_v | Battery | Static hold | **Wave** | Radial | Spacing |
|---|---|---|---|---|---|---|---|
| 145336 (0.90 m, r 0.54) | 40 | 0.5 / 1.6 | 4.14 V | 10.6 / 4.7 cm | 10.6 / 4.7 cm | 6.6 cm | 12.4° |
| 201004 (r 0.50) | 55 | 0.5 / 1.6 | 4.10 V | 7.9 / 4.9 cm | 7.8 / 4.9 cm | 5.5 cm | 9.9° |
| 202414 (r 0.55) | 70 | 0.5 / 1.6 | 3.83 V | 7.9 / 4.4 cm | 9.6 / 5.7 cm | 5.9 cm | 10.2° |
| **203710 (r 0.55)** | **70** | **0.7 / 2.0** | 3.78 V | **4.5 / 4.5 cm** | **5.0 / 4.7 cm** | **3.5 cm** | **5.2°** |

The push on each drone was the same in 202414 and 203710 (~9 cm/s²), so the halved xy error is the gains. z is
unchanged (the xy gains do not touch it): at 0.50 m pluto_2 / 4 / 5 overshoot the wave by ~15 % and pluto_7
undershoots (~83 %).

**Back to the old gains** (e.g. flying without P 70): `smc_xy_k: 0.5`, `smc_k_v: 1.6` in hardware.yaml, and the
slow plant in `test_smc_hardware_gains.py` back to `(0.9 * 0.78, 0.44, 0.40, ...)`.

Also on 2026-12-05: Task 2 defaults in `config/swarm.yaml` (`mission.task2`) are height **0.50 m, wave A 0.10** (flown above with
`wave_amplitude:=0.20`); the wave's pre-flight floor (`wave_leader.validate`) is 0.30 m (was 0.40), so A ≤ 0.20 at
0.50 m. During the wave the separation guard (`task1_wave_node`, `sep_guard` 0.50 m) pushes the references of
any measured pair closer than 50 cm apart (the CBF only runs during the assembly).

Logs: `logs/flights/<time>_swarm_task1/` (or `_swarm_task2`, `_swarm`): `run.csv`, `events.csv`, `meta.json`
(every drone in one table, [LOGGING.md](LOGGING.md)), `vf_cbf_report.txt`, `wave_report.txt`, `bag/`, `ros_log/`,
`camera/` with `video:=true`. Plots: `python3 scripts/plot_run.py <run folder>`.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| Gazebo window doesn't open | `xhost +local:docker` on the laptop |
| `ros2: command not found` | You're on the laptop: `docker compose exec dev bash` |
| Leftover nodes from an earlier run | `docker compose restart dev` |
| Drone `DOWN` on the router | Powered? Then calibration A with `--only <drone>` |
| "wrong AP password?" | Fix that drone's line in `pluto_swarm_bridge/config/ap_passwords.yaml` |
| No PnP calibration | Calibration D, or add `localization:=camera` |
| Drone reads tilted while level | Calibration B |
| Swarm: a drone's estimate sinks / drifts, router "own marker 0 %" | Its marker reads another ID: set `marker_id` in drones.yaml (pluto_7 carries ID 1; never fly pluto_1 with it); or a parked drone's marker in view: remove it or `num_markers:=` |
| Drone LED cycles colours, telemetry gaps | Bad Wi-Fi link: don't run `pluto_wifi_setup.py` just before flying (drones rejoin the router for ~1 min), one client per drone, laptop on Ethernet only |
| Run-away climb right after lift-off | The drone's own height sensor read 0 for 2-3 s (pluto_4, pluto_5): clean the sensor window underneath |
| A drone leaves the camera view near the image edge | The camera is not over the arena centre: `line_x` (swarm.yaml `mission:`), smaller `circle_radius` / `delta` |
| Stream of `Corrupt JPEG data` lines, torn / grey frames | USB link drops data: replug the webcam into another port, directly; `attach_video.sh` |
| `webcam_camera: cannot open /dev/videoN` | Another program has the camera (browser tab, another launch): close it |
| Localizer: `camera_info fx ... POSITIONS ARE WRONG` | arena_pnp.yaml was made with another camera: calibration D |
| Wave never starts with 4 drones | `form_tol_xy:=0.15` (check the startup line says 15 cm) |
| Ring: drones keep pushing each other apart, never "formed" | Ring too tight for their wander: `circle_radius:=0.50 line_x:=0.0` (4 drones) |
| 4 drones: no drones / camera box in RViz, no estimate | Fixed 2026-12-04 (numpy values in the launch parameters killed every estimator and swarm_viz) |
| A drone climbs by itself over one spot in the wave | Its height sensor sees something there (check the floor; `scripts/tof_monitor.py`) |
| "take-off aborted: slid 0.15 m on the floor" | Drone not lifting at full stick: set it down level, legs clear, props / battery. If the camera shows it never moved: its FC reads ~5° tilt on the floor (bent leg, something under it) and the estimate drifts; `pluto_check` should read roll / pitch within ±2° |
| 4-drone wave wobbles 10+ cm again | Angle-loop P lost on a battery swap: `pluto_pid ... --level-p 70` (the k 0.7 / k_v 2.0 gains assume it) |
| Camera rate drops / markers 0.5 s old | Laptop clock stepped (NTP): restart the launch |
