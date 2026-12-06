# Local changes to whycode-ros2

This package is third-party code (see `LICENSE`), copied in and patched for ROS 2 Humble.
Every change made here after the copy is recorded below.

## Distortion coefficients of any length (`src/whycode/CTransformation.cpp`)

`CTransformation::updateCameraParams` copied exactly five entries of `camera_info.d`
without checking its size. An uncalibrated camera driver sends an empty `d`, and a
`rational_polynomial` calibration sends eight, so it read past the end of the vector
(undefined behaviour: a crash or garbage marker positions). It now uses the first five
coefficients that exist (k1, k2, p1, p2, k3) and sets missing ones to 0.

Gazebo always publishes five, so simulation behaviour is unchanged.

## WhyCode IDs on by default (`config/default.yaml`)

`identify: True`, `id_bits: 7` (was `False` / `3`). The simulated drones now carry the
7-bit WhyCode markers from `world_setup/whycode_marker` (IDs 1..18, `pluto_i` has ID `i + 1`),
so `marker.id` in `/whycode_node/markers` names the drone. With `identify: True` a marker
whose code cannot be read is dropped for that frame.

## Hardware parameter file (`config/whycode_hw.yaml`)

New file: parameters for the real overhead camera (RealSense colour topics, 5-bit markers,
5.8 cm black ring, sweep-tested size limits and tolerances). Started by
`magis_ros_controller/launch/hw_whycode.launch.py`. `default.yaml` stays the simulation file.

## Drone naming in config comments (2026-11-30)

Comments in `config/default.yaml` and `config/whycode_hw.yaml` now use the repo-wide one-based drone
names: `pluto_N` carries marker ID N (was `pluto_i` = ID i + 1 / `pluto_0` = ID 1). No parameter changed.

## New drone markers (2026-12-02)

`config/whycode_hw.yaml`: `circle_diameter` 0.058 -> 0.060 for the new matte markers (6.0 cm black ring,
measured). IDs on the drones: pluto_2/3/4/5 -> 2/3/4/5, pluto_7 -> 1.

## Range scale fitted to the floor (2026-12-03)

`config/whycode_hw.yaml`: `circle_diameter` 0.060 -> 0.0584. With 0.060 every WhyCode range came out 2.7 % long
(two markers resting on drones read z -0.045 / -0.08 m instead of +0.03 m); 0.0584 is the effective size that puts
them on the floor. Either the print is ~5.84 cm or the webcam lens model is 2.7 % off; the fix is the same.

Later on 2026-12-03: back to `circle_diameter` 0.058, the value of the 2026-12-01 4-drone runs (192450 / 192653),
on request. Against the floor fit (0.0584) ranges read ~0.7 % short: drones at rest ~2 cm high.
