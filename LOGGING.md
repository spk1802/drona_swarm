# Run logging

One logger for every run: simulation and hardware, 1..N drones, the same files and the same columns.
The node is `run_logger` (`drona_controller/drona_controller/tools/run_logger.py`). Every launch file that
flies starts exactly one of them (a test checks this), so there is nothing extra to run.

```
<log_dir>/<run_name>/
├── run.csv            one row per tick (50 Hz), every drone side by side
├── events.csv         what happened and when (mode changes, phases, vision lost, failsafes, ...)
├── meta.json          how the run was set up (git commit, launch args, gains, drones, calibration, arena)
├── run_args.yaml      the launch arguments (as before)
├── <run_name>.csv     the old samples file (flight_csv format), task launches only
├── vf_cbf_report.txt  wave_report.txt     summaries from the formation / wave nodes (as before)
├── report.txt  top_view.png  position_time.png  error_time.png     flight report, hardware, one drone
├── bag/  ros_log/  camera/                rosbag, node logs, video (when switched on, as before)
└── plots/             scripts/plot_run.py output
```

## Where each launch writes

| Launch | Run folder | Turn off |
|---|---|---|
| `task1_run`, `task2_run` (sim) | `logs/task1_<method>_<assembly>_n<N>_<date>_<time>/` | `record:=false` |
| `hw_single_task1`, `hw_single_task2` | `logs/hw_single_task1_<date>_<time>/` (`log:=` logger, `record:=` bag) | `log:=false record:=false` |
| `hw_hold_pid` | `logs/flights/hold_pid_<date>_<time>/` | `log:=false` |
| `hw_swarm_hold` | `logs/flights/<time>_swarm/` | `log:=false` |
| `hw_swarm_task1`, `hw_swarm_task2` | `logs/flights/<time>_swarm_task1/` (`_swarm_task2`) | `log:=false` |
| magis `hw_hover`, `hw_swarm`, `hw_swarm_hover` | `logs/flights/hw_hover_<date>_<time>/` (`hw_swarm_`, `hw_swarm_hover_`) | `log:=false` |
| magis `sim_swarm` | `logs/magis_sim_swarm_<date>_<time>/` | `log:=false` |

`logs/` is git-ignored. `flight_logger` (both copies) is deprecated. No launch file starts it any more.

## Looking at a run

```bash
# inside the container
python3 /ws/src/drona_swarm/scripts/plot_run.py /ws/src/drona_swarm/logs/<run>      # -> <run>/plots/*.png
ros2 run drona_controller flight_report /ws/src/drona_swarm/logs/<run>               # one-drone runs
```

`plot_run.py` writes these plots. A plot is skipped (and named) when its data does not exist, for example the
battery in sim or the inter-drone distance with one drone.

| Plot | Shows |
|---|---|
| `axes_<drone>.png` | reference (dashed), estimate, camera measurement (dots), and ground truth in sim, for x, y and z |
| `error.png` | xy and z tracking error, every drone, with the wave part shaded |
| `top_view.png` | xy paths drawn as the camera sees them, with the arena box |
| `z_wave.png` | z reference vs estimate per drone, with the mean and max error during the wave |
| `min_distance.png` | minimum inter-drone distance, `d_s` when known, and when the CBF was active |
| `vision_timeline.png` | vision lost spans per drone, with every event labelled |
| `battery.png` | battery voltage (hardware) |
| `rc_effort.png` | RC roll and pitch (around 1500) and throttle |

`flight_report` (one drone) reads `run.csv` (or an old `flight.csv`) and writes `report.txt` plus its three plots.
`run_logger` runs it by itself at the end of a hardware single-drone run.

Reading `run.csv` in Python:

```python
import pandas as pd                     # or csv / numpy
df = pd.read_csv('run.csv')             # 'nan' reads as NaN
df['pluto_1_est_z'] - df['pluto_1_ref_z']
```

## run.csv

Fixed column order: the global columns first, then the same block of columns for each drone, named
`<drone>_<column>` (e.g. `pluto_1_ref_x`), in the order of the `drones` list. The header is the same in sim and on
hardware. A value that does not exist in this run, or has not arrived yet, is `nan`. Text columns hold `none`.
The newest value of each topic is kept until the next one arrives. The exception is `meas_*`, which is `nan` on
ticks with no new camera fix.

Positions are in metres in the flight frame: origin at the arena centre, +X image top, +Y image left, +Z up.

### Global columns

| Column | Unit | Source / meaning |
|---|---|---|
| `t` | s | time since the logger started (the ROS clock, so sim time in sim) |
| `t_wall` | s | Unix wall time |
| `t_sim` | s | sim clock (`nan` on hardware) |
| `part` | | `formation`, `wave` or `none`, from the status topics below |
| `phase` | | formation `LIFT` / `ASSEMBLE` / `HOLD` (or the planner leg name); wave `HOLD` / `TASK` / `DONE` / `POST` |
| `sigma`, `t_L` | -, s | wave virtual-leader progress and time (`/task*_wave/status`) |
| `mode` | | every drone's `flight_mode`, unique values joined by `/` |
| `cbf_active` | 0/1 | any CBF pair active in the last QP (`/vf_cbf_formation/status`) |
| `cbf_pairs` | | number of active CBF pair rows |
| `min_neighbor_dist` | m | smallest xy distance between two estimates (`nan` for one drone) |
| `qp_time_ms` | ms | last QP solve time |
| `cbf_slack` | | always `nan`: the QP has no slack variable (kept so the schema does not change if one is added) |

### Per-drone columns (`<drone>_...`)

| Column | Unit | Source |
|---|---|---|
| `ref_x/y/z` | m | `/<drone>/trajectory_ref` (formation / wave reference); `setpoint` when no reference was ever published |
| `sp_x/y/z` | m | `/<drone>/setpoint` (the stabilizer's setpoint) |
| `est_x/y/z`, `est_vx/vy/vz` | m, m/s | `/<drone>/state_estimate` |
| `gt_x/y/z` | m | `/<drone>/ground_truth/odom` (sim only) |
| `meas_x/y/z` | m | raw WhyCode marker, converted with the estimator's own frame parameters; `nan` without a new fix |
| `vision_ok` | 0/1 | `/<drone>/state_estimate/vision_ok` |
| `vision_age` | s | time since the last camera fix of this drone |
| `cam_latency` | s | receive time − image stamp of the last marker message (camera + WhyCode + PnP delay) |
| `cmd_vx/vy/vz`, `cmd_pitch`, `cmd_roll` | m/s, deg | SMC outer loop (`/<drone>/smc_debug`); `nan` with the PID stabilizer |
| `rc_roll/pitch/yaw/throttle/aux4` | µs | `/<drone>/rc_command`, what goes to the flight controller |
| `att_roll/pitch/yaw` | deg | `/<drone>/magis_attitude_deg` (flight controller attitude) |
| `vbat`, `current_a`, `mah_drawn`, `mah_remain`, `soc`, `bat_warn` | V, A, mAh, mAh, %, - | `/<drone>/battery` from MSP_ANALOG (hardware, ~2 Hz; `nan` in sim) |
| `msp_rtt`, `msp_drops` | ms, - | `/<drone>/msp_stats` (magis bridge) |
| `mode` | | `/<drone>/flight_mode` |

Not logged: commanded accelerations (`cmd_ax/ay`). No node publishes them, and adding them would change the
controller nodes.

## events.csv

`t_wall, t, drone, event, detail`. `t` is the same clock as `run.csv`. `drone` is the drone or the node that sent
the event.

| Event | From | Detail |
|---|---|---|
| `logger_start`, `logger_stop` | logger | drones, rate, sim/hardware; number of rows |
| `part` | logger | `formation -> wave` etc. |
| `vision_first_fix`, `vision_lost`, `vision_regained` | logger (from `vision_ok`) | regained: how long vision was lost |
| `battery_warn` | logger (from `/battery`) | warning level, voltage, SoC |
| `mode` | stabilizer (`/<drone>/events`) | `TAKEOFF -> HOLD (reason)` |
| `takeoff_abort`, `kill_height`, `land_fallback` | stabilizer | reason; height; why |
| `start`, `phase`, `done` | `vf_cbf_formation`, `swarm_formation` | stage changes (`LIFT -> ASSEMBLE at t=...`) |
| `carrot_reset`, `qp_infeasible`, `deadlock` | `vf_cbf_formation` | running total |
| `cbf_engaged`, `cbf_released` | `vf_cbf_formation` | active pairs, minimum distance |
| `state`, `phase`, `abort`, `timeout`, `paused_for_separation`, `resumed` | `task1_wave` / `task2_wave` | wave state machine |
| `land_all`, `mission_over` | `swarm_guard` | which drone triggered it |

For the magis stabilizers (no `/<drone>/events`), the logger writes the `mode` events itself from `flight_mode`,
without a reason. The nodes publish events on `std_msgs/String` topics as `event|detail`
(`drona_controller/tools/events.py`). Publishing them changes nothing in how the nodes behave.

## meta.json

Written at start and rewritten at the end (with `ended`, `rows`, `dropped`):
`started`, `sim`, `drones`, `rate_hz`, `ros_distro`, `git` (commit, branch, dirty), `frame`, `meas_frame` (the
marker → flight frame parameters), `marker_ids`, `arena` (size and offset), `targets` (per drone), `launch`
(one-line description), `launch_args` (from `run_args.yaml`), `controller` (params file path, sha256 and its
parameters; launch-time overrides), `drone_config` (the drones' `drones.yaml` entries, without the AP SSID),
and `calibration` (PnP calibration and camera intrinsics: path and sha256).

## The old samples file (`<run_name>.csv`)

The task launches still produce `<run>/<run_name>.csv` in the old `flight_csv` format (`t, t_sim, part, phase, sigma,
t_L, <drone>_{ref,gt,est}_{x,y,z}`). `run_logger` writes it (`legacy_csv:=`) during the run, from the formation and
wave parts. The formation and wave nodes no longer write it. One difference: heights in the formation rows are now
world heights; before, they were relative to each drone's start height (a few cm in sim).

## How it works

- Subscriptions only store the newest message. A 50 Hz timer builds one row and puts it on a queue, and a
  separate writer thread does all file writing. So the logger never slows a controller, and a slow disk only
  delays the files.
- Every row is flushed when written and `fsync`ed about once a second. A crash or `kill -9` keeps every complete
  row (tested).
- The queue holds 20 000 rows and events (over 6 min of rows at 50 Hz). If it fills, rows are dropped and counted in
  `meta.json` `dropped`.

Run it by hand:

```bash
ros2 run drona_controller run_logger --ros-args -p drones:="['pluto_1','pluto_4']" \
    -p out_dir:=/ws/src/drona_swarm/logs/manual_run -p marker_ids:="[1, 4]"
```

Parameters: `drones`, `rate` (50), `out_dir` (or `log_dir` + `run_name`), `is_sim`, `legacy_csv`, `report`,
`marker_ids`, `meas_topic` (`/{ns}/whycon/markers`), the estimator frame (`whycon_frame`, `arena_offset_x/y`,
`arena_swap_xy`, `arena_sign_x/y/z`, `camera_height`, `camera_x/y`), the status and event topic lists, and the
`meta.json` inputs (`run_args_file`, `params_file`, `overrides`, `drones_file`, `pnp_calib`, `intrinsics_file`,
`arena_size_x/y`, `targets`, `meta`). From a launch file, use `drona_controller.tools.run_logging.run_logger(...)`.

## Status

Tested in simulation: unit tests (schema, values, events, legacy file, meta, `kill -9`), every launch file
evaluated, and full runs of `task1_run n:=1` and `task2_run n:=4`. **Not tested on hardware yet**: the
battery, `msp_*` and `cam_latency` columns, the PnP measurement conversion and the hardware launch files.
Check them on the first flight.
