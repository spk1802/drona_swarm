# cam_testing diagnostics (debugging only)

> **In drona_swarm** (this workspace): the package is `/ws/src/drona_swarm/cam_testing`. Flights are the
> `drona_controller` hw launches (see the top-level `DETAILS.md`); they read `cam_testing/arena_pnp.yaml`, which
> `arena_pnp_calibrate.launch.py` writes with the webcam (marker centres; the corner method 2 of line_formation
> is not used here).
> Launches named below from `pluto_swarm_bridge` / `hw_hover` / `swarm.launch.py` belong to line_formation.

Tools for measuring how well the overhead camera and WhyCon work: accuracy against tape-measured points,
detection quality, latency, best camera settings, depth accuracy, and an ArUco alternative. **None of this is
needed to fly.** The production pieces (camera launch, arena calibration, viewer, per-drone poses) are in the
parent folder, see [../README.md](../README.md).

All tools are installed with the `cam_testing` package: `ros2 run cam_testing <script>` and
`ros2 launch cam_testing <file>.launch.py` work from any folder (after `cb`, which uses `--symlink-install`, so
results such as `sweep_results.csv` and `depth_accuracy.csv` are written into this folder, in git). Most of them
need the camera + WhyCon running in another terminal:

```bash
# Terminal 1 (keep running), arena calibration loaded
ros2 launch cam_testing whycon_detect.launch.py params:=/ws/src/cam_testing/whycon_arena_params.yaml calib:=/ws/src/cam_testing/arena_calib.yaml color_profile:=1280,720,30
```
Only one process can own the camera: `aruco_detect`, `depth_test` and `sweep.py` start their own camera, so stop
Terminal 1 first for those.

## Which tool for which problem

| Symptom | Tool | What to look at |
|---|---|---|
| Positions right on the floor but wrong once the drone climbs | PnP calibration (`../arena_pnp_calibrate.py`) | WhyCon's 4-corner calibration (`arena_calib.yaml`) drifts with height; use `arena_pnp.yaml` + `arena_pnp_localizer.py`. Compare `height_mode range` with `plane` to see WhyCon's distance error |
| Positions look off, wrong scale on one axis, drone lands in the wrong place | `arena_check.py` | per-marker bias vs tape points; check `dim_x/dim_y` in `../arena_calib.yaml` first (a wrong `dim_y: 1.5` scaled y by 1.5/1.8) |
| Marker drops out, id flickers or reads 0 | `detect_quality.py` | seen % and id stability per marker; then `min_size*`, `id_bits`, `num_markers`, lighting |
| Controller reacts late, oscillates; suspect camera delay | `latency_probe.py` | A (capture to arrival), B (WhyCon), end to end, fps, drops |
| Choosing resolution / fps / exposure / marker size for a new room or height | `sweep/` | `sweep_report.txt` ranking and smallest reliable marker size |
| Considering the depth stream (e.g. `use_rgbd`) | `depth/` | error, noise, fill rate at a known distance |
| WhyCon unusable and an alternative marker is needed | `aruco/` | ids and poses in the camera frame |

Results recorded so far (in the files here): `sweep/sweep_report.txt`, `sweep/sweep_results.csv`,
`depth/depth_accuracy.csv`, and the accuracy numbers in [../ARENA.md](../ARENA.md) and [../README.md](../README.md).

## Folder layout

| Path | Contents |
|---|---|
| `arena_check.py` | Accuracy of the calibrated arena frame against tape-measured points |
| `benchmarks/detect_quality.py` | Detection quality: seen %, id stability, size in px, jitter |
| `benchmarks/latency_probe.py` | Latency breakdown of camera + WhyCon |
| `sweep/sweep.py`, `sweep/analyse.py`, `sweep/sweep_stack.launch.py` | Automatic camera-settings sweep and its analysis |
| `sweep/sweep_results.csv`, `sweep/sweep_report.txt` | Recorded sweep results (D435i, 3 m, 6 and 8 cm markers) |
| `depth/depth_test.launch.py`, `depth/depth_accuracy.py`, `depth/set_depth_options.sh`, `depth/depth_accuracy.csv` | Depth accuracy test and results |
| `aruco/aruco_detect.launch.py`, `aruco/aruco_detect.py`, `aruco/aruco_params.yaml` | ArUco detection (evaluated, not adopted) |

The launch files here import `rs_common.py` and read `whycon_params.yaml` from the parent folder (`cam_testing/`),
so keep that relative layout if you move things.

## Arena accuracy (arena_check.py)
With Terminal 1 running, put markers lying still at points measured with a tape. Frame: (0,0) = corner marker at
the image bottom-left, x toward the image right, y toward the image top, z = height above the floor in metres.
```bash
ros2 run cam_testing arena_check.py --truth "0,0,0  2.0,0,0  0,1.8,0  2.0,1.8,0"     # corners of the 2.0 x 1.8 m arena
# PnP calibration (arena_pnp_localizer.py running): its z already points up
ros2 run cam_testing arena_check.py --topic /whycode_node/markers_arena --sign-z 1 --truth "1.35,0.80,0"
ros2 run cam_testing arena_check.py --truth "1.0,0.9,0  1.0,0.9,0.5"                  # centre, floor and 0.5 m up
```
It listens for 10 s (`--seconds`), printing nothing, then prints a table and exits: do not Ctrl+C it. "No messages
on /whycode_node/markers" means Terminal 1 is not running. Each still marker is matched to the nearest truth point.
* error mostly **noise**: nothing to calibrate; raise the resolution or enlarge the marker.
* constant **bias**: origin or tape error. Error growing with distance from the origin: wrong `dist_x/dist_y`
  (check `dim_x/dim_y` in `arena_calib.yaml`) or wrong `circle_diameter`.
* error growing toward the image edges: tilt/lens residual. Error changing with marker **height**: the 3D
  calibration is not loaded (`calib:=` missing) or `circle_diameter` is wrong.
* `--offset-x/--offset-y` shift the origin (e.g. `-1.0 -0.9` = arena centre); then give `--truth` in that frame.

## ArUco detection
```bash
ros2 launch cam_testing aruco_detect.launch.py
```
Set `dictionary` and `marker_length` (metres) in `diagnostics/aruco/aruco_params.yaml`. Publishes `/aruco/debug_image` and
`/aruco/poses` (camera frame), prints ids and positions, shows a window (`q` quits).

## Depth accuracy
Flat wall or board square to the camera, distance measured with a rangefinder.
```bash
ros2 launch cam_testing depth_test.launch.py        # args: depth_module.depth_profile:=, spatial_filter.enable:=, ...
ros2 run cam_testing set_depth_options.sh list          # emitter / laser / preset (run `list` first)
ros2 run cam_testing depth_accuracy.py --truth 1.50 --label high_accuracy
ros2 run cam_testing depth_accuracy.py --summary
```
Reports error, temporal noise, spatial RMS (plane fit), fill rate and target tilt; every run is appended to
`diagnostics/depth/depth_accuracy.csv`. `depth_test.launch.py` resets the camera on start (`initial_reset:=true`), which clears a
stuck "Depth stream start failure".

## Latency and detection quality
With `whycon_detect.launch.py` running:
```bash
ros2 run cam_testing latency_probe.py --seconds 30
ros2 run cam_testing detect_quality.py --seconds 20 --expect 3     # markers held still
```
* `latency_probe.py`: A = capture to image arrival, B = WhyCon (incl. queue) to result, A+B end to end, plus fps and
  dropped frames. The camera stamp is about mid-exposure, so exposure is not fully included.
* `detect_quality.py`: per marker seen %, id stability %, size in px, position jitter. Run it at each resolution/fps
  and pick the lowest-latency setting where seen % and id stability stay near 100.

## Settings sweep (find the best camera settings)

Finds the lowest-latency camera setting at which detection (and, for gear markers, identification) is reliable, and
tells you how big the marker on the drone must be and what identification costs.

Put ONE marker setup in view (e.g. 4 gear markers, 6 cm, 3 m), keep it still, stop other launch files, then run
inside the container, once per setup:

```bash
cd /ws/src/cam_testing/diagnostics/sweep
python3 sweep.py --list                                   # what will be tried
python3 sweep.py --setup plain_8cm --diameter 0.08 --markers 4 --no-id
python3 sweep.py --setup gear_6cm  --diameter 0.06 --markers 4 --id-bits 5 --ids 1,2,3,4
python3 analyse.py                                        # after all setups
```

* Varied by default (`--grid quick`, about 15 settings, ~8 min per setup): colour vs IR, resolution, fps,
  auto vs fixed exposure. `--grid full` adds more resolutions and exposures; `--only ir` filters.
* Per setting it logs: achieved fps, recall (markers found per frame), identification accuracy, spurious
  detections, pixel size, jitter, latency (A, B, end to end, p95), frames without result, WhyCon CPU.
* The projector is switched off (its dots would land on the markers); colour exposure is set with `ros2 param`.
* `analyse.py` writes `sweep_report.txt`: per-setup ranking, a settings x setups matrix, the smallest reliable
  marker in pixels and the diameter it implies at `--z` metres (default 4.4 m, corner of a 3.5 m arena at 12 ft),
  and the gear-vs-plain cost. Thresholds are options (`--min-recall`, `--min-id`, `--margin`, ...).
* First results (RealSense D435i, 3 m, 6 and 8 cm, indoor light): colour 640x480 @60 with auto exposure passed all
  four setups at about 21 ms (WhyCon about 1 ms); IR 848x480 or 640x480 @90 reached about 11-12 ms but only for
  8 cm markers (6 cm gear markers could not be decoded in IR). Fixed short exposures (5 ms colour, 4 ms IR) lost
  most detections, so use auto exposure. Detection worked down to about 12 px marker diameter on colour. One 15 s
  run per setting: repeat the finalists. Gear identification cost almost no time on colour.
* Output files: `sweep_results.csv` (raw, appended per run; delete it to start over) and `sweep_report.txt`
  (regenerated by `analyse.py`).
* Identification accuracy is the share of detections carrying the marker's most common id (and the ids must be
  exactly `--ids`). WhyCon keeps the previous id when a decode fails, so this can look better than raw decoding.
* Latency of the plain-marker route excludes your own identification step: add it yourself.

