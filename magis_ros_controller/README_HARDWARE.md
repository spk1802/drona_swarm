# Pluto 1.2 (MagisV2) — same stack in simulation and on the real drone

```
                 SIMULATION                                   REAL DRONE
 Gazebo ── magis_fc_node (MSP server :2323)        Pluto 1.2 / MagisV2 (WiFi, 192.168.4.1:23)
                 ▲  MSP over TCP                                ▲  MSP over TCP
                 └──────────────── pluto_msp_bridge ────────────┘   (25 Hz, the reference team packets)
                        │ /pluto_1/imu, /tof, /magis_attitude_deg   ▲ /pluto_1/rc_command
 overhead cam ─ whycode_node ─► state_estimator (EKF) ─► pluto_stabilizer ◄─ mission_node
```

Everything right of the bridge is identical in sim and on hardware. `config/sim_msp.yaml`
and `config/hardware.yaml` carry the same controller gains, expressed in MagisV2's own stick
semantics (tilt angle via the firmware expo curve, climb rate via ALT_HOLD); only
geometry/network settings differ. the reference team's hardware-proven setup (MSP link, AUX4 arming,
firmware LAND, ~1 m hover) is the template.

## 1. Rehearse in simulation through the hardware path

Every terminal: `source /opt/ros/humble/setup.bash && source ~/pluto_ws/install/setup.bash`

```bash
P=$(ros2 pkg prefix magis_ros_controller)/share/magis_ros_controller/config/sim_msp.yaml
R="-r /pluto_1/imu:=/pluto_1/msp/imu -r /pluto_1/tof:=/pluto_1/msp/tof -r /pluto_1/magis_attitude_deg:=/pluto_1/msp/magis_attitude_deg"

# T1  Gazebo
GZ_SIM_RESOURCE_PATH=~/pluto_ws/src/world_setup/drona_models gz sim -r ~/pluto_ws/src/world_setup/pluto_world.sdf
# T2  spawn + gz bridge
ros2 launch magis_ros_controller spawn_pluto.launch.py
# T3  WhyCon
ros2 run whycode whycode_node --ros-args -r __node:=whycode_node -p use_sim_time:=true --params-file $(ros2 pkg prefix whycode)/share/whycode/config/default.yaml
# T4  simulated MagisV2 FC (RC only via MSP, like the real one)
ros2 run magis_ros_controller magis_fc_node --ros-args --params-file $P
# T5  MSP bridge -> 127.0.0.1:2323
ros2 run magis_ros_controller pluto_msp_bridge --ros-args --params-file $P
# T6  state estimator (FC attitude + WhyCon + ToF)
ros2 run magis_ros_controller state_estimator --ros-args --params-file $P $R
# T7  outer loop (hardware gains)
ros2 run magis_ros_controller pluto_stabilizer --ros-args --params-file $P $R
# T8  mission
ros2 run magis_ros_controller mission_node --ros-args -p use_sim_time:=true -p waypoints:="[0.0,0.0,1.0, 0.4,0.0,1.0, 0.0,0.0,1.0]"
```

## 2. Real drone

The Gazebo, spawn and `magis_fc_node` terminals go away; the bridge talks to the Pluto.

```bash
P=$(ros2 pkg prefix magis_ros_controller)/share/magis_ros_controller/config/hardware.yaml
# Laptop on the Pluto WiFi. Overhead RealSense + WhyCode (whycode/config/whycode_hw.yaml, section 3):
ros2 launch magis_ros_controller hw_whycode.launch.py
ros2 run magis_ros_controller pluto_msp_bridge --ros-args --params-file $P
ros2 run magis_ros_controller state_estimator  --ros-args --params-file $P
ros2 run magis_ros_controller pluto_stabilizer --ros-args --params-file $P
ros2 run magis_ros_controller mission_node     --ros-args -p waypoints:="[0.0,0.0,1.0]"
```

The stabilizer arms and takes off **by itself** once WhyCon has been locked for
`lock_settle_time` (2 s). Emergency stop: `ros2 topic pub --once /pluto_1/land std_msgs/msg/Empty`
or just Ctrl-C the stabilizer — the bridge sends `MSP_SET_COMMAND 2` (land) when
`rc_command` goes stale for 0.5 s, and again when the bridge itself exits.

### Geometry / setup (must match `hardware.yaml`)
- Camera looks **straight down**. World frame: origin on the floor under the lens,
  **+X = top of the image, +Y = left of the image, +Z up**.
- `camera_height` = lens height above the floor; `marker_z_offset` = WhyCon disc height above
  the drone's base. WhyCode `circle_diameter` = the printed marker's outer black diameter;
  inner white circle must be 33/70 of it.
- Put the drone down **facing the top of the image** before starting the estimator — yaw is
  zeroed at start-up (WhyCon has no heading; the reference team calibrated yaw the same way).
- Keep waypoints inside the camera footprint; losing the marker for 1 s triggers landing.

### One launch: hover or waypoints on the real drone
`hw_hover.launch.py` starts camera + WhyCode, `cam_testing arena_pnp_localizer.py`, bridge, estimator,
stabilizer and mission (details at the top of the file). Arguments include `target_z`, `hold_time`,
`waypoints:="x,y,z  x,y,z ..."`, `mission:=false`, `color_profile` and `adaptation:=true` (adaptive PID).
(The C++ port `magis_controller_cpp` and its `impl:=cpp` were removed from this repo; Python only.)

### Flight log and report
`hw_hover.launch.py` (and `hw_swarm`, `hw_swarm_hover`) start drona_controller's `run_logger`
(`log:=false` turns it off). Every flight gets `logs/flights/hw_hover_<date>_<time>/` with `run.csv`,
`events.csv`, `meta.json`, and for one drone the flight report (`report.txt`, `top_view.png`, `position_time.png`,
`error_time.png`). See [LOGGING.md](../LOGGING.md) for the columns.
Rerun the report: `ros2 run drona_controller flight_report <run folder>`; plots for any run:
`python3 /ws/src/drona_swarm/scripts/plot_run.py <run folder>`. `flight_logger` is deprecated.
The expected path before the first mission setpoint is the stabilizer's take-off target (0, 0, `target_z`).

### PnP calibration (recommended)
Calibrate with `cam_testing` (5 floor markers, steps in
[cam_testing/README.md](../cam_testing/README.md#pnp-arena-calibration-use-this-for-flying)), then fly with
WhyCode camera-centric and the PnP localizer in between:
```bash
ros2 launch magis_ros_controller hw_whycode.launch.py num_markers:=1      # no calib:=
ros2 run cam_testing arena_pnp_localizer.py                               # -> /whycode_node/markers_arena
```
In `config/hardware.yaml`:
```yaml
    whycon_frame: arena
    whycon_topic: /whycode_node/markers_arena
    arena_swap_xy: true
    arena_sign_x: 1.0      # arena y (image top)   -> +X
    arena_sign_y: -1.0     # arena x (image right) -> -Y
    arena_sign_z: 1.0      # the PnP localizer already gives z = height up
```
`arena_offset_x/y` work as below (0 = origin at the bottom-left corner marker; minus half of each side = arena
centre: `-1.295` / `-0.985` for the current 2.59 x 1.97 m ArUco arena, the `hw_hover.launch.py` defaults). Same bench check:
marker toward the image top = x grows, toward the image left = y grows, lifted = z grows.

### Arena calibration instead of camera_height (WhyCon's own, floor level only)
By default (`whycon_frame: camera`) the estimator needs a hand-measured `camera_height` and a camera
pointing exactly straight down. With `whycon_frame: arena` it uses the 4-corner WhyCon calibration
from the `cam_testing` package instead, so height and tilt are measured automatically.

1. Calibrate once (4 corner markers on the floor, nothing else in view; steps in
   [cam_testing/README.md](../cam_testing/README.md#overhead-arena-hardware-flights)):
   ```bash
   ros2 launch cam_testing whycon_detect.launch.py params:=/ws/src/cam_testing/whycon_arena_params.yaml color_profile:=1280,720,30
   ros2 run cam_testing arena_calibrate.sh <dist_x_m> <dist_y_m>
   ```
2. In `config/hardware.yaml` set `whycon_frame: arena`. Offsets 0 keep the origin on the bottom-left
   corner marker; `arena_offset_x: -<dist_x>/2`, `arena_offset_y: -<dist_y>/2` move it to the arena
   centre. Then `cb`. With the origin on a corner, set `init_x/init_y` to the drone's start point.
3. Fly with the calibration loaded:
   ```bash
   ros2 launch magis_ros_controller hw_whycode.launch.py num_markers:=1 calib:=/ws/src/cam_testing/arena_calib.yaml
   ros2 run magis_ros_controller state_estimator --ros-args --params-file $P
   ```
   Remove the corner markers from view (or raise `num_markers`) before flying.

The estimator maps WhyCon's arena frame to its own (+X image top, +Y image left, +Z up). WhyCode's
auto-calibration (`CWhycode::autoCalib`) puts the origin at the corner marker at the image
**bottom-left**, x toward the image right (`calib_dist_x`), y toward the image top (`calib_dist_y`),
z down. Defaults: `arena_swap_xy: true`, `arena_sign_x: 1`, `arena_sign_y: -1`, `arena_sign_z: -1`.
**Check before flying:** move a marker toward
the image top (x of `/pluto_1/state_estimate` must grow), toward the image left (y must grow) and lift
it (z must grow). If an axis is wrong, flip `arena_sign_x/y` or `arena_swap_xy`. Start the drone within
1.5 m (`reacquire_radius`) of the origin: the first WhyCon fix is matched against `init_x/init_y`.
`use_rgbd` still uses `camera_height` (it is off on hardware).

### Bench checks before the first flight (props off)
1. `ros2 topic echo /pluto_1/magis_attitude_deg` — tilt the **right side down**: x (roll)
   goes **positive**; tilt the **nose down**: y (pitch) goes **positive**; rotate
   **counter-clockwise** seen from above: z (yaw) **increases**. Otherwise flip the matching
   entry in `att_signs`.
   **WhyCode yaw** (`use_whycon_yaw: true`). Yaw comes from the marker's ID-ring angle:
   `yaw = whycon_yaw_sign * (Marker.angle - whycon_angle_ref)`.
   - Marker check: `ros2 topic echo /whycode_node/markers --field markers`, turn the drone one
     full circle by hand. `angle` must change smoothly through 360 deg (no jumps, no repeat
     twice per turn). Do it for every marker ID.
   - Mounting calibration, once per drone (the marker may be stuck at any angle): nose
     exactly toward the image top, then `ros2 run magis_ros_controller whycode_yaw_calib`.
     It saves the angle per marker ID to `config/marker_yaw_refs.yaml` (other IDs are kept, so
     calibrate drones one at a time). Each estimator reads the file once at start-up
     (`yaw_refs_file`) and uses the entry of the marker ID it tracks. An ID missing from the
     file: a warning, and that drone must start facing the image top. Re-calibrate an ID if
     its marker is re-stuck or moved to another drone. `yaw_ref:=` (hw_hover) and
     `yaw_refs:="..."` (hw_swarm_hover) override the file.
   - Sign: rotate the drone counter-clockwise seen from above; the estimator log line
     `yaw=... (cam ..., raw_angle ..., corr ..., upd N/M)` must show `cam` **increasing**,
     otherwise set `whycon_yaw_sign: 1.0`. At start it logs `WhyCode heading locked: yaw ...`.
   - Heading hold: `pluto_stabilizer` keeps the heading it had at take-off
     (`hold_takeoff_yaw`), gently (`kp_yaw`, `yaw_deadband_deg`, `yaw_slew_rc_per_s`,
     `max_yaw_rc`), with AUX1 = 2000 (firmware MAG hold off). Back to the firmware's
     magnetometer hold: `aux1: 1000`, `kp_yaw: 0.0`.
2. `ros2 topic echo /pluto_1/tof` — ~0 on the ground, correct height when lifted by hand.
3. Move the drone by hand under the camera: `/pluto_1/state_estimate` x grows toward the
   image top, y toward the image left.
4. Only then, optionally: check `/pluto_1/imu` (at rest z ≈ +9.8; nose down → x positive with
   FLU) and set `acc_signs`, then `use_imu_accel: true` for faster position response.
5. Trims: `trim_roll`/`trim_pitch` are per-drone (the reference team used 6/4).

### Flight modes sent by the bridge (MagisV2 `RxConfig.cpp`)
AUX1 = 1000 (MAG heading hold; HEADFREE at 1500 would rotate the sticks a second time),
AUX2 = 1000 (developer mode off), AUX3 = 1500 (ALT_HOLD: throttle 1460–1540 = hold),
AUX4 = 1500 armed / 1000 disarmed. The firmware disarms by itself on a crash (tilt > 70° or
~1.2 g sideways) and lands 1.5 s after RC frames stop: keep disturbance tests gentle.

### What is assumed and not yet verified on hardware
- Throttle semantics are now taken from the firmware source (ALT_HOLD, 1500 ± 40 hold);
  the outer loop sends climb-rate requests, so no hover-throttle tuning is needed.
- `MSP_ALTITUDE` comes from the ToF when fitted; the estimator treats it as the ToF.
- Attitude sign convention follows Cleanflight (Magis is derived from it) — check 1 above.

## 3. Overhead camera: RealSense + WhyCode

Files: `whycode-ros2/config/whycode_hw.yaml` (detector parameters),
`magis_ros_controller/launch/hw_whycode.launch.py` (camera + detector),
`scripts/whycode_viewer.py` (prints detections, shows the debug image).

```bash
ros2 launch magis_ros_controller hw_whycode.launch.py                 # 848x480 @ 60, 1 marker
python3 /ws/src/scripts/whycode_viewer.py --camera-height 2.86        # second terminal
```
Launch arguments: `color_profile:=WxH,fps`, `num_markers:=N`, `params:=<yaml>`.
One process at a time can own the camera: stop a launch (Ctrl+C, wait a few seconds) before
starting another. A window failing with `could not connect to display`: run `xhost +local:` on
the host. `Protocol error ... UVCIOC_CTRL_QUERY` messages are harmless when frames arrive
(`ros2 topic hz /camera/camera/color/image_raw`). The camera IMU cannot start in the container.

### Markers
- Hardware uses `whycon_gen 5` markers: 5 ID bits, IDs 1..6, `id_bits: 5`. Drones carry
  IDs 1..4 (`pluto_1` = ID 1); 5 and 6 are spare (e.g. arena corners). The simulation keeps
  its 18 7-bit markers (`config/default.yaml`), so it never repeats IDs for up to 18 drones.
- `circle_diameter` = outer diameter of the **thick** black ring, measured on the print
  (current markers: 0.058 m). The thin outline around a printed marker is only a cut line.
- Print matt (no gloss), high contrast, and mount flat on top of the drone.

### Camera settings (sweep results)
Sweep: RealSense D435i, 3 m, indoor light, 4 markers, 6 and 8 cm, plain WhyCon and 5-bit
markers, 15 s per setting.

| Setting | Recall / ID, 6 cm 5-bit | End-to-end latency | Notes |
|---|---|---|---|
| colour 640x480 @ 60, auto exposure | 100% / 100% | ~21 ms | lowest latency that passed every setup |
| colour 848x480 @ 60, auto exposure | 100% / 100% | ~22 ms | default of `hw_whycode.launch.py` |
| colour 1280x720 @ 30, auto exposure | 100% / 100% | ~45 ms | 1.5x more pixels per marker |
| colour, fixed short exposure (5 ms) | 51-98% | | loses detections: keep auto exposure |
| IR 848x480 / 640x480 @ 90 | 0% ID on 6 cm | ~12 ms | IR only works for >= 8 cm markers |

- WhyCode itself takes ~1 ms per frame; identification costs no measurable time.
- Smallest reliable black-ring diameter: ~16 px for 5-bit markers (design for >= 20 px),
  ~10 px for plain WhyCon. Pixel diameter = D x fx / distance, fx ~ 607 px at 848x480 or
  640x480, ~911 px at 1280x720.
- 5.8 cm marker at 848x480: ~12 px on the floor under a 3 m camera (the sweep's 6 cm at 3 m
  passed at 12 px), ~18 px at 1 m hover. Little margin: lower the camera, add light or use
  1280x720 if IDs flicker near the ground or at the image edges.

### Camera placement
- Rigid mount, looking straight down, centred over the flight area. The estimator assumes
  no tilt: each degree of tilt adds about 5 cm of x/y error at 3 m.
- Field of view at height H: about 1.4 H x 0.8 H (3 m: ~4.2 x 2.3 m). Keep flights in the
  central ~80% of the image.
- Even, diffuse light; no sunlight patches or glare.
- Intrinsics come factory-calibrated in `camera_info`; no checkerboard calibration needed.
- USB 3 extension cables longer than ~3-5 m often fail.

### First check: is localisation right? (no flight)
Camera + `hw_whycode.launch.py` + viewer, one marker, tape measure. World frame: origin on the
floor under the lens, +X = image top, +Y = image left (mark both on the floor).

| Move the marker | Expected (`/whycode_node/markers`, camera-centric) |
|---|---|
| flat on the floor at the image centre | `x` ~ camera_height, `y` ~ 0, `z` ~ 0 |
| 50 cm toward the image top | `z` +0.50 |
| 50 cm toward the image left | `y` +0.50 |
| lifted 50 cm (box) | `x` -0.50, `y` and `z` unchanged |
| everywhere | error of a few cm, `id` steady |

- `x` off by a constant factor: `circle_diameter` is wrong.
- Good at the centre, stretched at the edges: check `camera_info` / tilt.
Then repeat with the marker on the drone (powered, props off), the bridge and the
estimator from section 2, and compare `/pluto_1/state_estimate` with the tape.

### Not carried over
WhyCode's own arena calibration (`coords_method` 1/2, `calib_file`, 4 corner markers) gives
coordinates in an arena frame. `state_estimator` expects camera-centric output
(`coords_method: 0`) and does its own camera-to-world conversion, so that calibration is not
used here.
