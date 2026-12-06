# USB webcam instead of the RealSense

> **In drona_swarm** (this workspace): the package is `/ws/src/drona_swarm/cam_testing`. Flights are the
> `drona_controller` hw launches (see the top-level `DETAILS.md`); they read `cam_testing/arena_pnp.yaml`, which
> `arena_pnp_calibrate.launch.py` writes with the webcam (marker centres; the corner method 2 of line_formation
> is not used here).
> Launches named below from `pluto_swarm_bridge` / `hw_hover` / `swarm.launch.py` belong to line_formation.

Every flight launch can take its video from **either** camera. **The default is the USB webcam**:

```bash
...                        # webcam (default)
... camera:=webcam         # same, written out
... camera:=realsense      # RealSense instead
```

Only the video source changes. `webcam_camera.py` publishes on the RealSense's own topics
(`/camera/camera/color/image_raw` and `.../camera_info`), so WhyCode, the arena (PnP) calibration, the localizer,
the estimators, the controllers and the loggers are the same code with the same settings.

A webcam has **no factory calibration**, so it needs two calibrations of its own before it can fly:

| | RealSense | Webcam |
|---|---|---|
| lens model | factory (in the camera) | **checkerboard**, step 4 → `cam_testing/webcam_intrinsics.yaml` |
| arena calibration (5 floor markers) | `cam_testing/arena_pnp.yaml` | step 5 → `cam_testing/arena_pnp.yaml` (drona_swarm: the webcam is the flight camera) |
| exposure / focus | driver parameters | `cam_testing/webcam_params.yaml` |
| depth stream | yes (not used in flight) | none |

The two sets of files are separate: switching cameras needs no editing, and never overwrites the other one.
**Never run both cameras at once** (they would publish the same topics).

## Files

| File | What it is |
|---|---|
| `webcam_find.py` | tells which `/dev/videoN` is the webcam, and its modes and controls |
| `webcam_params.yaml` | device, resolution, focus, exposure (used by the node and by the checkerboard tool) |
| `webcam_camera.py` | ROS 2 node: webcam → image + camera_info |
| `webcam.launch.py` | camera feed only |
| **`webcam_checkerboard_calibrate.py`** | **the checkerboard calibration** |
| `webcam_common.py` | shared code |

All commands run **inside the container** unless marked *host*.

## 0. Once, after getting these files
New programs need a build: `cb` (or `cd /ws && colcon build --symlink-install`), then
`source /ws/install/setup.bash`.

## 1. Plug in and find the webcam
1. Plug the webcam in (a USB port directly on the PC if possible).
2. *host:* `bash scripts/attach_video.sh` — creates the `/dev/video*` nodes in the running container. Repeat after
   every replug and every container restart.
3. `ros2 run cam_testing webcam_find.py`

It lists every camera and prints **Webcam to be used: /dev/videoN**. With `device: "auto"` it picks the one external
USB camera; the laptop's built-in camera and the RealSense are never picked automatically. If it reports more than
one candidate (or your built-in camera is not marked as built-in), set `device` in `webcam_params.yaml` to the USB id
it prints, e.g. `device: "046d:0823"` (the id stays the same after replugging; `/dev/videoN` may not).

## 2. Settings (`webcam_params.yaml`)
| Setting | Default | Notes |
|---|---|---|
| `width`, `height`, `fps` | 1280, 720, 30 | flight launches pass `color_profile:=W,H,fps`, which overrides these. The mode must be in the MJPG list of step 1 |
| `autofocus`, `focus` | false, 0 | **lock the focus**; 0 is "far" on Logitech. Pick the value that is sharpest on a marker at flight distance |
| `auto_exposure`, `exposure_ms` | true, 10 | false = fixed exposure time. Shorter = less motion blur, needs light |
| `gain` | -1 (leave) | raise it when a short exposure is too dark |
| `power_line_hz` | 50 | mains frequency |

Change a value live to try it: `ros2 param set /webcam_camera exposure_ms 8.0` (then write it into the file).
**Changing `focus`, `zoom` or the resolution after step 4 means redoing steps 4 and 5.** Exposure and gain can be
changed any time.

## 3. Look at the feed
```bash
ros2 launch cam_testing webcam.launch.py                                   # terminal 1
ros2 run rqt_image_view rqt_image_view /camera/camera/color/image_raw      # terminal 2 (host once: xhost +local:)
```
The node prints the frame rate every 5 s. Before step 4 it says the camera model is rough: fine for looking only.
Set focus now (`ros2 param set /webcam_camera focus 17`, look at fine detail at flight distance). Stop the launch
(Ctrl+C) before step 4: only one program can use the camera.

## 4. Checkerboard calibration
**Prepare a board.** Print a checkerboard and fix it **flat** on something rigid. `--board` counts the **inner**
corners: 10 x 7 squares = `9x6`. Measure one square with calipers. Bigger boards are easier: if the camera is already
mounted high, use large squares (60–100 mm) and bring the board closer to the camera.

**Run** (the focus and resolution must be the ones you will fly with):
```bash
ros2 run cam_testing webcam_checkerboard_calibrate.py --board 9x6 --square-mm 40
```
1. A window opens. Hold the board so the corners are drawn on it, and keep it still for a moment: the view saves
   itself. `SPACE` saves one by hand, `u` removes the last, `q` finishes, `ESC` aborts.
2. Collect about 35 views: **move the board to every part of the image** (red rectangles mark empty parts), especially
   the corners and edges; near and far; tilted up to about 40° in different directions.
3. It calibrates and prints the result. Target **RMS below 0.5 px**; up to 1.0 px is accepted, above that nothing is
   saved. Heed the warnings (areas not covered, odd optical centre).

Output: `cam_testing/webcam_intrinsics.yaml`. The views are kept in `logs/webcam_calibration/<time>/`.

| Option | Default | |
|---|---|---|
| `--square-mm` | required | side of one square |
| `--board` | `9x6` | inner corners |
| `--frames` | 35 | views to collect |
| `--color-profile W,H,fps` | from `webcam_params.yaml` | |
| `--device` | from `webcam_params.yaml` | |
| `--images DIR` | | recompute from saved views, no camera |
| `--out`, `--save-dir`, `--params` | | other file locations |
| `--no-window` | | no display: auto-capture only, Ctrl+C to finish |
| `--force` | | save even above 1.0 px |

## 5. Arena calibration with the webcam
Same method and markers as for the RealSense ([README.md](README.md#pnp-arena-calibration-use-this-for-flying)):
mount the webcam looking straight down, put the 5 floor markers at the positions in `arena_pnp_markers.yaml` (image
bottom-left = origin), only those markers in view, and keep them still (marker centres; drona_swarm does not use
line_formation's corner method 2).
```bash
ros2 launch cam_testing arena_pnp_calibrate.launch.py method:=aruco          # webcam, 1280x720 at 60 fps
```
Wait for `Saved .../arena_pnp.yaml`, then Ctrl+C. Check the printout: RMS below 2 px, camera height and
tilt plausible. `method:=whycode` works too.

The webcam may see less (or more) floor than the RealSense: all 5 markers must be in the picture, and flights must
stay inside it (the checkerboard result prints the horizontal field of view).

**Redo this step** whenever the camera moves, or after a new checkerboard calibration.

## 6. Check detection and positions before flying
Props off / drones disarmed.
```bash
ros2 launch magis_ros_controller hw_whycode.launch.py camera:=webcam num_markers:=1          # terminal 1

CAM=$(dirname $(readlink -f $(ros2 pkg prefix cam_testing)/share/cam_testing/webcam_common.py))   # terminal 2
ros2 run cam_testing arena_pnp_localizer.py --ros-args -p calib:=$CAM/arena_pnp_webcam.yaml -p print:=true
```
Put a marker at tape-measured points, on the floor and raised to flight height, and compare. Move it quickly and watch
for lost detections.

To only watch the detections (no calibrations needed): `ros2 launch cam_testing whycon_detect.launch.py camera:=webcam`
and `ros2 run cam_testing whycon_viewer.py`.

`circle_diameter` in `whycode-ros2/config/whycode_hw.yaml` must match your markers: with the ArUco arena calibration
nothing corrects a wrong value, and heights come out scaled.

## 7. Fly: the usual command (the webcam is the default)
```bash
ros2 launch pluto_swarm_bridge hw_swarm_hover.launch.py drones:=1,4 camera:=webcam
ros2 launch pluto_swarm_bridge swarm_hover.launch.py localization:=true camera:=webcam
ros2 launch magis_ros_controller hw_hover.launch.py camera:=webcam
ros2 launch magis_ros_controller hw_swarm.launch.py camera:=webcam
ros2 launch magis_ros_controller hw_swarm_hover.launch.py camera:=webcam
ros2 launch magis_ros_controller hw_yaw_calib.launch.py camera:=webcam        # marker yaw calibration
```
Everything else (arguments, logs, stop commands) is as before. Add `camera:=realsense` to use the RealSense (it then also needs its own `arena_pnp.yaml`).

First time: check the links and marker locks without taking off. `pluto_swarm_bridge hw_swarm_hover.launch.py ...
mission:=false` waits on the ground. **`hw_hover.launch.py mission:=false` still arms and takes off** — only run it
with the props off.

The launch stops before starting anything, with the reason, if the webcam calibrations are missing, belong to another
resolution, or the arena calibration was made with another lens model (for example the RealSense's file).

| Launch argument (webcam) | Default | |
|---|---|---|
| `color_profile:=W,H,fps` | `1280,720,30` | must equal the calibrated size |
| `webcam_device:=` | from `webcam_params.yaml` | `/dev/videoN` or USB id |
| `webcam_params:=` | `cam_testing/webcam_params.yaml` | another settings file |
| `webcam_intrinsics:=` | `cam_testing/webcam_intrinsics.yaml` | another checkerboard result |
| `pnp_calib:=` | `cam_testing/arena_pnp_webcam.yaml` | another webcam arena calibration |

`enable_depth`, `depth_profile`, `align_depth` and the RealSense `config_file:=` exposure method do nothing with the
webcam.

## What differs in flight
* **Rolling shutter and exposure**: set `auto_exposure: false` and a short `exposure_ms` if detection drops while the
  drone moves; test it.
* **Delay**: frames carry the driver's capture time when it provides one (the node prints `capture->publish N ms`;
  otherwise `stamped on arrival`, and `stamp_offset_ms` can compensate).
* **Orientation**: world +X is the image top, as with the RealSense. Mount the webcam the same way round, or redo the
  marker yaw calibration.
* The RealSense-only tools (`diagnostics/sweep`, `depth`, `arena_flatness`) do not drive the webcam.

## Troubleshooting
| Message / symptom | Do |
|---|---|
| `no webcam found` / `[no /dev node ...]` | plug in, *host:* `bash scripts/attach_video.sh` |
| `more than one camera matches` | set `device:` to the USB id in `webcam_params.yaml` |
| `cannot open /dev/videoN` | another launch or program is using the camera |
| `gives WxH, not ...` | choose an MJPG mode listed by `webcam_find.py` |
| `settings not applied: ...` | the camera lacks that control; usually harmless, check the picture |
| only a few fps | dim light with auto exposure: add light, or fixed `exposure_ms` below 33 |
| `Corrupt JPEG data ...` lines | harmless when the frame rate is right; otherwise try another port / cable |
| window does not open | *host:* `xhost +local:` |
| launch says the arena calibration has a different lens model | redo step 5 after step 4 |

## Tested so far
With a **synthetic** webcam (a rendered video with known lens and camera pose): the checkerboard tool recovered focal
length and centre within 1 px; the arena calibration launch found the camera within 3 mm; a marker at 0.5 m height was
localised within 2 mm; every flight launch expands to the webcam node and webcam calibration, and with
`camera:=realsense` to exactly the same nodes and parameters as before. **Not yet tried with a physical webcam**: the
camera controls, the capture timestamps, the preview window, real image quality and flight.
