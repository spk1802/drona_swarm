# cam_testing: real-camera tests with an Intel RealSense

> **In drona_swarm** (this workspace): the package is `/ws/src/drona_swarm/cam_testing`. Flights are the
> `drona_controller` hw launches (see the top-level `DETAILS.md`); they read `cam_testing/arena_pnp.yaml`, which
> `arena_pnp_calibrate.launch.py` writes with the webcam (marker centres; the corner method 2 of line_formation
> is not used here).
> Launches named below from `pluto_swarm_bridge` / `hw_hover` / `swarm.launch.py` belong to line_formation.

This folder is the ROS 2 package `cam_testing` (`/ws/src/cam_testing` in the container,
`~/pluto_ws/src/cam_testing` on the host). Everything here runs **inside the dev container**
(`docker compose exec dev bash`, after `cb`), against a RealSense D435/D435i. Topics appear under `/camera/camera/...`. One process at a time can own the camera: stop a running
launch (Ctrl+C once, wait a few seconds) before starting another.

## Camera: RealSense or USB webcam
The overhead camera can be the Intel RealSense (default) or a USB webcam: add `camera:=webcam` to the launch commands.
Only the video source changes. **Setting up a webcam (finding it, checkerboard calibration, arena calibration, flying)
is in [WEBCAM.md](WEBCAM.md).** The rest of this page is written for the RealSense.

## Before you start
* Camera plugged in after the container started? Run **on the host**: `bash scripts/attach_video.sh` (creates the
  `/dev/video*` nodes in the container; repeat after every replug or camera reset). See [README_HARDWARE.md §3](../magis_ros_controller/README_HARDWARE.md#3-overhead-camera-realsense--whycode).
* A window that fails with `could not connect to display`: run `xhost +local:` once on the host.
* The launch files print `Warning: Parameter 'params' is not supported ...` (and similar). That is the RealSense
  launch file noticing our own launch arguments; it is harmless.

## As a ROS 2 package
This folder is the `cam_testing` package. After `cb` (it must be `colcon build --symlink-install`, so results
such as `sweep_results.csv` and `arena_calib.yaml` are still written here and not into `install/`):
```bash
ros2 launch cam_testing whycon_detect.launch.py
ros2 run cam_testing whycon_viewer.py                  # also arena_localizer.py, arena_calibrate.sh
# diagnostics: same command form, e.g. ros2 run cam_testing arena_check.py (list in diagnostics/README.md)
```
Full paths also work (`ros2 launch /ws/src/cam_testing/whycon_detect.launch.py`, `python3 /ws/src/cam_testing/whycon_viewer.py`).

## What is here

Production (used to run the camera and calibrate the arena):

| Path | What it does |
|---|---|
| `whycon_detect.launch.py` | Camera colour stream + `whycode_node` (WhyCon). Args: `camera:=realsense\|webcam`, `params:=`, `color_profile:=1280,720,30`, `calib:=` |
| `WEBCAM.md` | USB webcam instead of the RealSense: step-by-step |
| `arena_methods/` | `layout.py`: marker layout and the arena-size cross-check of the calibration |
| `webcam_find.py`, `webcam_camera.py`, `webcam.launch.py`, `webcam_params.yaml` | Find the webcam, publish it on the RealSense topics, its settings |
| `webcam_checkerboard_calibrate.py` | **Checkerboard lens calibration of the webcam** (writes `webcam_intrinsics.yaml`) |
| `webcam_common.py` | Used by the webcam tools; not run directly |
| `whycon_params.yaml` | Bench parameters, currently set for the sweep's test markers: 5-bit gear, 4 markers, 6 cm, small `min_size` |
| `whycon_arena_params.yaml` | Overhead-arena parameters: 5-bit markers, corner + drone markers, `calib_dist_x/y` (2.0 / 1.8 m) |
| `arena_pnp_calibrate.py` | **Use for flying.** Camera pose from 5 floor markers with solvePnP: `--method aruco` (5 ArUco) or `whycode` (4 WhyCode corners + 1 WhyCon centre); saves `arena_pnp.yaml` |
| `arena_pnp_calibrate.launch.py` | Camera + calibration in one command, `method:=aruco` (default) or `whycode` |
| `arena_pnp_localizer.py` | Arena x/y/z of each marker from `arena_pnp.yaml`, correct at flying height; publishes `/whycode_node/markers_arena` |
| `arena_pnp_markers.yaml` | Tape-measured positions and ids of the 5 floor markers: `corners`/`centre` (WhyCode) and `aruco:` (ArUco) |
| `arena_flatness.py` / `.launch.py` | Floor flatness heatmap from the depth stream, using the 5 ArUco markers as reference; separate from the calibration (see below) |
| `arena_calibrate.sh` | WhyCon's own 4-corner calibration, saves `arena_calib.yaml`. Right on the floor, drifts with height |
| `arena_calib.yaml` | WhyCon's 4-corner calibration (2.0 x 1.8 m), loaded with `calib:=` |
| `whycon_viewer.py` | Prints each detection (id, x/y/z, size) and shows the annotated image |
| `arena_localizer.py` | Publishes `/drone_<id>/pose` (arena metres) per drone from the WhyCon markers |
| `rs_common.py` | Helper used by the launch files to start the RealSense driver; not run directly |
| `ARENA.md` | Camera placement, tilt tolerance, resolution needs, calibration and frame conventions |

Debugging only, in [diagnostics/](diagnostics/README.md):

| Path | What it does |
|---|---|
| `diagnostics/arena_check.py` | Calibrated positions vs tape-measured points: error, bias, noise per marker |
| `diagnostics/benchmarks/` | `detect_quality.py` (seen %, id stability, jitter) and `latency_probe.py` (where the latency goes) |
| `diagnostics/sweep/` | Automatic camera-settings sweep (`sweep.py`, `analyse.py`, `sweep_stack.launch.py`) and its past results |
| `diagnostics/depth/` | RealSense depth accuracy test (depth is not used in flight) |
| `diagnostics/aruco/` | ArUco detection, an alternative marker system that was evaluated and not adopted |

## WhyCon detection
```bash
ros2 launch cam_testing whycon_detect.launch.py
ros2 run cam_testing whycon_viewer.py               # second terminal
```
Publishes `/whycode_node/markers` and `/whycode_node/debug_image`.
* Markers made with `whycon_gen N` need `id_bits: N` in the params file (and the same `id_samples`/`hamming_dist`),
  else ids collapse or flicker. `N=4` gives 3 distinct ids, `N=5` gives 6. `id_bits` needs a restart to change.
* `num_markers` = markers you expect in view. Too high makes WhyCon search the whole image for the missing ones (slow).
* Match markers by `Marker.id`, never by their position in the array.
* Small or far markers: `min_size`, `min_size_inner` and `min_size_outer` are absolute pixel areas. The old values
  (100/30/30) rejected a 6 cm marker at 3 m (about 12 px across at 848x480) almost every frame. Current values are
  30/8/15; raise them only if you get false detections.
* Symptoms of wrong params: only 1 of N markers found = `num_markers` too low; ids flickering or stuck at 0 =
  `id_bits` differs from the `whycon_gen` value; rarely any detection on small markers = `min_size*` too high.

## RealSense exposure and gain
By default the RealSense colour stream uses auto exposure. To fix the exposure (shorter exposure = less motion blur,
needs light or more gain), put the settings in a small file and pass it as `config_file:=`. The exposure unit is 0.1 ms
(`100` = 10 ms). Inside the container:
```bash
printf 'rgb_camera.enable_auto_exposure: false\nrgb_camera.exposure: 100\nrgb_camera.gain: 128\n' > /ws/src/exposure.yaml
ros2 launch cam_testing whycon_detect.launch.py config_file:=/ws/src/exposure.yaml
```
* The same `config_file:=/ws/src/exposure.yaml` can be added to any launch that starts the RealSense
  (`hw_whycode`, `hw_hover`, `hw_swarm_hover`, the `pluto_swarm_bridge` launches, ...). Without it: auto exposure.
* The launch prints `Parameter 'rgb_camera.exposure' in config file is not supported`; the values are still applied.
  Check: `ros2 param get /camera/camera rgb_camera.exposure` (should print 100).
* RealSense only: the webcam's exposure is set in `webcam_params.yaml` (see [WEBCAM.md](WEBCAM.md)).

## PnP arena calibration (use this for flying)
The camera pose comes from the **centres** of the 5 floor markers (line_formation's corner method 2 is not used in
drona_swarm: 2.9 px against 0.3 px on 2026-12-03).

WhyCon's own 4-corner calibration (`arena_calibrate.sh`, next section) is right on the floor but drifts once a marker
is raised: at flying height the drone's x/y came out wrong. The PnP calibration fixes that:

* `arena_pnp_calibrate.py` solves the camera's full 3D pose (position + tilt, so also its **height**: nothing to
  measure by hand) from **5 floor markers** with `cv2.solvePnP`, and saves it to `arena_pnp.yaml`.
* `arena_pnp_localizer.py` puts each WhyCon marker (the drone) on its exact pixel ray from the camera, at WhyCon's
  distance x `range_scale`. Distance noise then goes almost only into z, so x/y stay accurate at any height. It
  publishes `/whycode_node/markers_arena` (arena metres, z = height up). The C++ estimator can do the same
  in-process (`hw_hover.launch.py impl:=cpp`).
* Frame: origin = the corner marker at the image **bottom-left**, x = image right, y = image top, z up.
* Same **colour profile** for calibration and flight (the localizer logs an error otherwise). Intrinsics come from
  the RealSense factory `camera_info`: no checkerboard needed.

### Current arena (ArUco)
5 ArUco markers, `DICT_4X4_250`, 150 mm prints, flat on the floor. Centre-to-centre tape distances: 2.70 m along x,
1.60 m along y; the centre marker in the middle. As seen in the camera image:
```
 image top
   id 4 (0, 1.60)            id 3 (2.70, 1.60)
                id 0 (1.35, 0.80)
   id 1 (0, 0)  origin       id 2 (2.70, 0)
 image bottom
```
These live in the `aruco:` section of `arena_pnp_markers.yaml`. The IDs only have to match where each marker really
lies in the image; marker size and rotation do not matter (centres = intersection of each square's diagonals).
The flight launch puts its origin at the arena centre: `hw_hover.launch.py` defaults `arena_offset_x/y` to
`-1.35` / `-0.80` (half of each side). Change both files together if the markers move.

### 1. Calibrate
Only the 5 floor markers in view, nothing on the floor in between, keep still:
```bash
ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco color_profile:=1280,720,30
```
Starts the camera, waits 6 s, collects 5 s, prints the result and saves `/ws/src/cam_testing/arena_pnp.yaml`; then
Ctrl+C. Check the printout:
* all 5 ids found (`id N seen ...x`); "aruco id N not found": dictionary, id or field of view;
* RMS reprojection error < 2 px; one marker much worse = its position or id in the yaml is wrong;
* camera height positive, about the real height (3.4 m), tilt a few degrees;
* "Calibration rejected ... mirrored": the yaml layout is a mirror image of the real one (ids swapped top/bottom or
  left/right). That once put the camera below the floor, made z grow downward and drove the drone into the net, so
  the calibration and the localizer now refuse it.

WhyCode floor markers instead (4 WhyCode corners + 1 WhyCon centre, `corners:`/`centre:` sections; also measures
WhyCon's range error `range_scale`): `method:=whycode`. With ArUco, `range_scale` is stored as 1.0 (or
`range_scale:=`), so `circle_diameter` in `whycode_hw.yaml` must match the drone marker's real size.

### 2. Test the calibration (drone marker, props off)
Remove the floor markers (or leave them; ArUco markers are not WhyCon markers). Put the drone's WhyCon marker in view.
```bash
# Terminal 1 (keep running): camera + WhyCode, camera-centric, SAME colour profile, 1 marker
ros2 launch magis_ros_controller hw_whycode.launch.py num_markers:=1 color_profile:=1280,720,30
# Terminal 2 (keep running): live arena position of the marker
ros2 run cam_testing arena_pnp_localizer.py --ros-args -p print:=true
```
* Put the drone on the floor on the centre marker's spot: about x 1.35, y 0.80, z 0.0 (plus the marker's height
  above the floor). On a corner spot: that corner's numbers.
* Lift it to a measured height (a box, a stand): z follows, x/y stay (this is what failed with WhyCon's own
  calibration).
* Steady numbers need a steady detection: if values jump or freeze, see
  [diagnostics/README.md](diagnostics/README.md) (`detect_quality.py`).

Accuracy as a table (Terminal 3, drone still at a tape-measured point; one point per run is fine):
```bash
ros2 run cam_testing arena_check.py --topic /whycode_node/markers_arena --sign-z 1 --truth "1.35,0.80,0"
```
`--sign-z 1` because the localizer's z already points up. It listens 10 s, then prints error, bias and noise.
* Floor check that ignores WhyCon's distance: `arena_pnp_localizer.py --ros-args -p height_mode:=plane -p
  plane_height:=0.0 -p print:=true` intersects the ray with the floor; compare with the default `range` mode to see
  how far off WhyCon's distance (z) is.

### 3. Fly
See [README_HARDWARE.md](../magis_ros_controller/README_HARDWARE.md#one-launch-hover-or-waypoints-on-the-real-drone):
`ros2 launch magis_ros_controller hw_hover.launch.py color_profile:=1280,720,30` (props-off bench check first with
`mission:=false`). Each flight is logged to `logs/flights/<date-time>/` with expected vs actual path, error
statistics and plots (README_HARDWARE.md, "Flight log and report"). Recalibrate whenever the camera moves or the
colour profile changes.

`world_setup/calibration_python_codes/` holds the original ArUco + homography version this replaces (floor-plane
only, needs checkerboard intrinsics). It is kept for reference and not used.

## Arena floor flatness (depth heatmap)

Checks how flat the floor is, separately from the calibration (nothing it writes is used in flight). The
arena must be empty apart from the 5 ArUco markers.

```bash
ros2 launch cam_testing arena_flatness.launch.py                     # 10 s average, 3 cm cells
ros2 launch cam_testing arena_flatness.launch.py seconds:=20 cell:=0.05
```

Colour and depth both run at 1280x720 @ 30 with depth aligned to colour. The script averages the depth
frames, reads the 3D position of each ArUco marker from the depth, fits the arena frame to the taped
positions in `arena_pnp_markers.yaml` (origin bottom-left marker, x image right, y image top, z up) and bins
every floor pixel into a grid. Results go to `logs/flatness/<date-time>/`:

| File | Content |
|---|---|
| `height_vs_markers.png` | floor height relative to the plane through the markers (the drone's z = 0) |
| `bumps.png` | height relative to the best-fit floor plane: tilt removed, only bumps and dips |
| `noise.png` | noise of each cell; high-noise cells (shiny or dark spots) are not trustworthy |
| `report.txt` | marker fit residuals, camera height from depth, depth-scale check against the tape, floor tilt, bump/dip statistics and their locations |
| `grid.csv`, `flatness.npz`, `color.png` | raw grid values, arrays and the camera image |

Single depth pixels are noisy at 3 m (about 3 cm). Averaging many frames over a 3 cm cell brings this down
to a few millimetres, so features smaller than about 3-5 mm are not reliable. `spatial_filter:=true`
smooths the depth but also hides small bumps.

## Overhead arena: WhyCon's own calibration (floor level only)
Arena: 4 corner markers flat on the floor, measured centre to centre with a tape (current arena: 2.0 m along the
image's horizontal edge = `dist_x`, 1.8 m along its vertical edge = `dist_y`). WhyCode puts **(0,0) on the corner
marker at the image bottom-left**, x toward the image right, y toward the image top.

Before calibrating, in `whycon_arena_params.yaml`: `num_markers: 4` (only the corners in view), `circle_diameter` =
outer ring of your printed markers, `calib_dist_x/y` = your tape values.

```bash
# Terminal 1 (keep running): camera + WhyCon, only the 4 corner markers in view
ros2 launch cam_testing whycon_detect.launch.py params:=/ws/src/cam_testing/whycon_arena_params.yaml color_profile:=1280,720,30
# Terminal 2 (runs ~10 s, then exits): calibrate, saves /ws/src/cam_testing/arena_calib.yaml
ros2 run cam_testing arena_calibrate.sh 2.0 1.8
grep dim_ /ws/src/cam_testing/arena_calib.yaml                  # must show dim_x: 2. and dim_y: 1.8
# Terminal 1: Ctrl+C, then restart with the calibration loaded (every later run)
ros2 launch cam_testing whycon_detect.launch.py params:=/ws/src/cam_testing/whycon_arena_params.yaml calib:=/ws/src/cam_testing/arena_calib.yaml color_profile:=1280,720,30
# Terminal 2: live positions (z = height), Ctrl+C to stop
ros2 run cam_testing whycon_viewer.py
# Terminal 2 (optional, diagnostics/): accuracy at tape-measured points; wait ~10 s for the table, do not Ctrl+C
ros2 run cam_testing arena_check.py --truth "0,0,0  2.0,0,0  0,1.8,0  2.0,1.8,0"
# Terminal 2: poses per drone as /drone_<id>/pose
ros2 run cam_testing arena_localizer.py
```
* Origin at the arena centre instead of the corner: add `-p offset_x:=-1.0 -p offset_y:=-0.9` to `whycon_viewer.py` /
  `arena_localizer.py`, or `--offset-x -1.0 --offset-y -0.9` to `arena_check.py` (then give `--truth` in that frame).
* `arena_calibrate.sh` overwrites `arena_calib.yaml`: copy the old one first if you want to keep it. Its two arguments
  override `calib_dist_x/y` in the params file; a wrong value scales that axis (y read 1.5 m with `dim_y: 1.5`).
* Recalibrate whenever the camera or a corner marker moves.

**Flying with the calibration (magis stack):** `state_estimator` reads the same frame with
`whycon_frame: arena`. See [magis_ros_controller/README_HARDWARE.md](../magis_ros_controller/README_HARDWARE.md#arena-calibration-instead-of-camera_height)
("Arena calibration instead of camera_height").

* WhyCon's calibrated frame has the bottom-left corner at (0,0) and its **z points down**. `arena_localizer.py`, `whycon_viewer.py`,
  `arena_check.py` and `outer_loop_node` therefore take an origin offset and flip z (`sign_z`/`arena_sign_z`, default -1,
  so z = height). Raw `/whycode_node/markers` is unshifted and unflipped. Details in [ARENA.md](ARENA.md).
* `whycon_viewer.py` accepts the same `-p offset_x:= -p offset_y:= -p sign_z:=`.
* `whycon_arena_params.yaml` (8 markers, 10 cm) is an alternative to `whycon_params.yaml` if you track drones plus
  corner markers at once; `params:=` selects it.
* Measured on hardware (2.0 x 1.8 m, ~3 m up, 1280x720-class settings, 6 cm 5-bit gear markers): x/y within about 2 cm
  up to 0.33 m height, z within about 3 cm, noise a few mm. A marker at 1.5 m was 7.7 cm off in y; a floor tilt of ~2 degrees
  (the calibrated "up" is the corner-plane normal) or a leaning stand explains it. Check with a plumb line (ARENA.md).
* A raised marker looks displaced in the image (perspective); the 3D calibration (`coords_method 2`, used whenever
  `calib:=` is given) removes it. Never use `coords_method 1` for flying markers.

## Diagnostics (debugging only)
Accuracy, latency, depth and camera-settings tools live in [diagnostics/](diagnostics/README.md). They are not part
of the flight setup; use them when detection, positions or latency look wrong. Start with the symptom table in
[diagnostics/README.md](diagnostics/README.md).

## Known issues
* `Protocol error ... UVCIOC_CTRL_QUERY` messages come from the V4L2 backend of the image's librealsense; they are
  harmless when frames arrive (check `ros2 topic hz`). A libusb-backend build (Dockerfile) would remove them.
* The IMU (gyro/accel) cannot be enabled in the container (read-only sysfs); the launch files keep it off.
* USB 3 extension cables longer than about 3-5 m often fail; a camera on a USB 2 link cannot do 1280x720 depth.
