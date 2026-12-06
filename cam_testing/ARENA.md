# Overhead-camera arena (WhyCon + RealSense)

## Hardware layout
```
 camera (looks down, ~2.5-3 m up)
        |
   +----+-------------------+
   | C1                  C2 |   C1..C4 = corner markers lying FLAT ON THE FLOOR
   |        arena           |   drones (ids 1-4) carry a marker on top, flat
   | C4                  C3 |
   +------------------------+
```
* Markers: `whycon_gen 5` (4 bits only has 3 ids, 5 bits has 6). Drones use ids 1-4; corners can be any id (e.g. 5, 6).
* Print flat, matt (no gloss), high contrast, same outer diameter as `circle_diameter` in `whycon_arena_params.yaml`.
* Corners: measure the centre-to-centre distance along each side with a tape. This is the scale of the whole system.
  Corners should form a rectangle (use a square / diagonal check). Whatever the sketch above shows, WhyCode's
  auto-calibration (`CWhycode::autoCalib`) puts (0,0) on the corner at the image **bottom-left**,
  (dist_x,0) bottom-right, (0,dist_y) top-left, (dist_x,dist_y) top-right: x = image right, y = image up.

## Camera placement
* Mount it rigidly (clamped to a frame/ceiling), pointing roughly straight down, centred over the arena.
* **It does not need to be perfectly level.** The 4-corner calibration measures the floor plane relative to the camera,
  so tilt and rotation about the vertical are calibrated out. Aim for within ~10 degrees of straight down; more tilt
  makes the markers elliptical at the edges and hurts detection. If the camera is bumped, recalibrate.
* Cover the arena with margin: D435 colour FOV is about 69 x 42 degrees, so at height H the view is roughly 1.4H x 0.8H
  (3 m up: ~4.2 x 2.3 m). Keep the whole flight area in the central ~80 % of the image.
* Resolution matters for decoding the gear code. Sweep result (3 m, 6 cm markers): 12 px across decoded reliably at
  640x480/848x480 colour; 1280x720 gives ~3x lower position noise. Too small -> flickering or wrong ids.
* Even, diffuse light; avoid sunlight patches and glare on the floor markers.

## Calibration
1. Camera intrinsics: the RealSense ships factory-calibrated and publishes them on `camera_info`, which whycode uses.
   No checkerboard calibration is normally needed.
2. Set the measured side lengths: either edit `calib_dist_x/y` in `whycon_arena_params.yaml` or pass them to the script (step 4).
   `calib_dist_x` = distance along the image's horizontal edge, `calib_dist_y` = along its vertical edge.
   The script's two arguments overwrite both; give the real tape values every time.
3. Start detection (container), with only the 4 corner markers visible (drones away):
   `ros2 launch cam_testing whycon_detect.launch.py params:=/ws/src/cam_testing/whycon_arena_params.yaml color_profile:=1280,720,30`
4. In a second terminal: `ros2 run cam_testing arena_calibrate.sh <dist_x> <dist_y>`
   (runs auto-calibration, switches to `coords_method 2`, saves `arena_calib.yaml`).
5. From now on restart with `... calib:=/ws/src/cam_testing/arena_calib.yaml`.
6. Verify: `ros2 topic echo /whycode_node/markers` with a marker put on each corner at floor level; positions should read
   about (0,0), (dist_x,0), ... and z about 0. Then lift one to a known height (e.g. 0.5 m on a box): x/y must NOT shift.
   (If you use `coords_method 1` instead, x/y of anything above the floor are scaled wrongly by H/(H-h): use 2.)

## Using it
`ros2 run cam_testing arena_localizer.py` publishes `/drone_<id>/pose` (arena metres) per drone.
`outer_loop_node` accepts `-p frame:=arena -p marker_id:=<id>` to follow one drone from these coordinates.
Altitude from marker size is the least accurate axis: keep using the drone's ToF for z.

## Accuracy check (do this after calibrating)
Calibration only fixes the frame; measure what you actually got with `diagnostics/arena_check.py` (details in
[diagnostics/README.md](diagnostics/README.md)):
```bash
# markers lying still at tape-measured points (bottom-left corner = 0,0; x = image right, y = image up; z = height in m)
ros2 run cam_testing arena_check.py --truth "0.5,0.5,0  1.75,0.5,0  3.0,0.5,0  1.75,1.75,0  0.5,3.0,0  3.0,3.0,0"
# repeat with the same markers raised to the drone flying height (e.g. on a box/stand): add ,0.5 etc.
```
It prints per-marker mean position, noise (std) and error. Read it like this:
* error is mostly **noise**: nothing to calibrate, raise the resolution (jitter fell from ~20 mm at 848x480 to ~6 mm at
  1280x720 in the sweep) or enlarge the marker;
* constant **bias** in x/y: origin/rotation or tape error; scale error growing with distance: wrong tape distances or
  `circle_diameter` (measure the printed outer black circle with calipers);
* error growing toward the image edges: lens/tilt residual; error that changes with the **height** of the marker: the
  3D calibration (`coords_method 2`) is not in use, or `circle_diameter` is wrong.

Expected accuracy: x/y from the circle centre is the good axis (1 px is about Z/fx = 4/900 = 4-7 mm at 1280x720); z comes
from the apparent marker size, so 1 px of size error on a 12-25 px marker is several percent of the distance: expect
centimetres, not millimetres. Use the drone's own ToF for altitude if you need better.

## Moving the origin (e.g. to the arena centre)
WhyCon's calibrated frame always has the first corner (C1) at (0,0). To centre it, shift in our own nodes (WhyCon is
untouched): offset = the arena coordinate you want C1 to have, e.g. for a 2.0 x 1.8 m area centred on the origin
`offset_x = -1.0`, `offset_y = -0.9`.
* `arena_localizer.py`: `-p offset_x:=-1.0 -p offset_y:=-0.9` (the published `/drone_<id>/pose`)
* `arena_check.py --offset-x -1.0 --offset-y -0.9` (then give `--truth` in the shifted frame)
* `outer_loop_node`: `-p arena_offset_x:=-1.0 -p arena_offset_y:=-0.9`
Raw `/whycode_node/markers` and `whycon_viewer.py` stay unshifted. Axis directions do not change; flip with the
`sign_x` / `sign_y` parameters of `outer_loop_node` if needed.

## z axis direction
Verified on hardware: after the 3D calibration WhyCon's z points DOWN (marker 17 cm above the floor read z = -0.160).
Our tools therefore flip it (`sign_z: -1` in `arena_localizer`, `whycon_viewer`, `arena_check --sign-z`,
`arena_sign_z` in `outer_loop_node`) so z is height above the floor. Raw `/whycode_node/markers` keeps WhyCon's sign.
