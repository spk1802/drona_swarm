# magis_ros_controller

Python (`ament_python`) control stack for Pluto 1.2 drones running MagisV2 firmware, for ROS 2 Humble. It holds a MagisV2 flight-controller emulator for Gazebo Harmonic (`magis_fc_node`, with an MSP TCP server), an MSP bridge to the real drone (`pluto_msp_bridge`, `192.168.4.1:23`), an adaptive-EKF state estimator fusing IMU / ToF / WhyCon (overhead camera), an outer-loop position stabilizer with a flight state machine, multi-drone WhyCon marker association, a waypoint mission node and a swarm formation planner (line / circle / wave). The same nodes fly the simulated and the real drone (the C++ port `magis_controller_cpp` was removed). Real-drone notes: [README_HARDWARE.md](README_HARDWARE.md). Planner: [magis_ros_controller/planner/README.md](magis_ros_controller/planner/README.md).

## Dependencies & Build

| Kind | Packages |
|---|---|
| Internal (this workspace) | `whycode_interfaces` (build), `whycode` (exec, launched by `sim_swarm.launch.py`) |
| External ROS 2 | `rclpy`, `std_msgs`, `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `trajectory_msgs`, `actuator_msgs`, `ros_gz_bridge`, `ros_gz_sim` |
| Assets (not a package) | `../world_setup/pluto_world.sdf`, `../world_setup/drona_models/pluto_drone/pluto.urdf.xacro` (needs `xacro`, `gz sim`) |

Inside the container (`/ws`):

```bash
colcon build --symlink-install --packages-select whycode_interfaces whycode magis_ros_controller
source install/setup.bash
```

## Flight Controller / Bridge Setup

- **Gazebo resources.** The launch files locate `world_setup/` themselves (`$PLUTO_WS_SRC`, then the repo root, then `/ws/src/drona_swarm`, `/ws/src`) and prepend `world_setup/drona_models` to `GZ_SIM_RESOURCE_PATH` for `gz sim`. Set `PLUTO_WS_SRC` only if the repo lives elsewhere.
- **Gazebo transport.** `GZ_IP` / `IGN_IP` default to `127.0.0.1` (set by the launch files).
- **Simulated MSP.** Each `magis_fc_node` serves MSP over TCP on `msp_port` (default `2323`; in the swarm launch `pluto_N` uses `msp_port + N - 1`). `pluto_msp_bridge` connects with `host:=127.0.0.1 port:=2323` (`config/sim_msp.yaml`).
- **Real Pluto.** Join the drone's WiFi; `pluto_msp_bridge` talks MSP over TCP to `host:=192.168.4.1 port:=23` (`config/hardware.yaml`). Per-drone trims (`trim_roll`, `trim_pitch`), `camera_height` and `marker_z_offset` must be measured; see [README_HARDWARE.md](README_HARDWARE.md).
- No MicroXRCEAgent / PX4 is used.

## Launch Arguments (`launch/`)

`sim_pluto.launch.py`: Gazebo + one Pluto + gz bridge + simulated FC (optionally the MSP bridge).

| Argument | Default | Description |
|---|---|---|
| `ns` | `pluto_1` | Drone namespace |
| `x`, `y`, `z` | `0.0`, `0.0`, `0.1` | Spawn position [m] |
| `gui` | `true` | `false` runs `gz sim -s --headless-rendering` |
| `msp_port` | `2323` | FC emulator MSP TCP port |
| `use_msp_bridge` | `false` | `true`: FC takes RC only over MSP and `pluto_msp_bridge` republishes telemetry on `/<ns>/msp/*` (hardware-identical path) |

`sim_swarm.launch.py`: Gazebo + N Plutos (`pluto_1..pluto_{N}`) at random positions, WhyCode, association, per-drone estimator and stabilizer.

| Argument | Default | Description |
|---|---|---|
| `n` | `4` | Number of drones |
| `seed` | `-1` | Spawn-position seed (`-1` = random) |
| `x_range`, `y_range` | `0.5`, `1.0` | Spawn box half-widths [m] |
| `min_separation` | `0.5` | Minimum spawn spacing [m] |
| `target_z` | `0.8` | Hover height [m] |
| `gui` | `true` | Gazebo GUI and WhyCode GUI |
| `msp_port` | `2323` | MSP port of `pluto_1`; `pluto_N` uses `msp_port + N - 1` |
| `auto_takeoff` | `true` | `false`: drones wait on the ground for `swarm_formation_node` |
| `impl` | `python` | `cpp` for FC, association, estimators, stabilizers |
| `controllers` | `true` | `false`: simulation only (no WhyCode / estimators / stabilizers) |

`spawn_pluto.launch.py`: spawn one Pluto into a running `pluto_world` and bridge its topics.

| Argument | Default | Description |
|---|---|---|
| `ns` | `pluto_1` | Drone namespace |
| `x`, `y`, `z` | `0.0`, `0.0`, `0.1` | Spawn position [m] |
| `bridge_shared` | `true` | Also bridge `/clock` and the overhead camera (only one drone should) |

`spawn_swarm.launch.py`: legacy all-in-one launch (hard-coded spawn list, currently one drone).

| Argument | Default | Description |
|---|---|---|
| `start_gazebo` | `false` | Also start Gazebo with `pluto_world.sdf` |

### `hw_hover.launch.py` (real drone)
Camera + WhyCode, PnP localizer (`cam_testing`), MSP bridge, estimator, stabilizer, mission, flight logger.
Details: [README_HARDWARE.md](README_HARDWARE.md#one-launch-hover-or-waypoints-on-the-real-drone).

| Argument | Default | Description |
|---|---|---|
| `color_profile` | `848,480,60` | RealSense colour stream; must match the PnP calibration |
| `pnp_calib` | `/ws/src/cam_testing/arena_pnp.yaml` | PnP calibration file |
| `target_z` | `0.5` | Hover height [m] |
| `waypoints` | empty | `"x,y,z  x,y,z ..."` [m], origin arena centre, +X image top, +Y image left; empty = hover at (0, 0, `target_z`) |
| `hold_time` | `15.0` | Hold at each waypoint [s]; lands after the last |
| `tolerance` | `0.15` | Hold timer starts within this distance [m] |
| `arena_offset_x`, `arena_offset_y` | `-1.295`, `-0.985` | Minus half the arena sides: origin at the arena centre |
| `impl` | `python` | `cpp`: C++ bridge / estimator (with in-process PnP) / stabilizer / mission |
| `adaptation` | `false` | `true`: adaptive PID (`pluto_apid_stabilizer`) |
| `use_tof` | `false` | `true`: feed the downward ToF to estimator and stabilizer |
| `mission` | `true` | `false`: no mission (bench test: arms and holds `target_z`) |
| `log`, `log_dir` | `true`, `logs/flights` | run_logger (drona_controller, [LOGGING.md](../LOGGING.md)) and where its run folder goes |
| `params` | `config/hardware.yaml` | Parameters for bridge, estimator, stabilizer |
| `start_delay` | `4.0` | Seconds before the estimator starts |

## ROS 2 Interface

Executables: `magis_fc_node`, `pluto_msp_bridge`, `state_estimator`, `pluto_stabilizer`, `pluto_apid_stabilizer` (adaptive PID variant, see its docstring; `sim_swarm.launch.py adaptation:=true`), `mission_node`, `drone_association`, `estimator_monitor`, `swarm_formation_node`, `crossing_test_node` (sim test), `outer_loop_node` (legacy). Topics are per drone, shown for `<ns>` (e.g. `pluto_1`). All nodes use QoS depth 10 unless noted.

| Direction | Name | Type | QoS / Notes |
|---|---|---|---|
| Sub (FC, estimator) | `/<ns>/imu` | `sensor_msgs/Imu` | From Gazebo bridge |
| Sub (FC, estimator) | `/<ns>/tof` | `sensor_msgs/LaserScan` | Downward ToF |
| Sub (FC, estimator) | `/<ns>/magnetic_field` | `sensor_msgs/MagneticField` | |
| Sub (estimator) | `/<ns>/air_pressure` | `sensor_msgs/FluidPressure` | |
| Sub (FC, bridge) / Pub (stabilizer) | `/<ns>/rc_command` | `std_msgs/Int16MultiArray` | RC sticks; FC subscribes only when `use_ros_rc:=true` |
| Pub (FC) | `/<ns>/command/motor_speed` | `actuator_msgs/Actuators` | To Gazebo |
| Pub (FC, bridge) | `/<ns>/magis_attitude_deg` | `geometry_msgs/Vector3Stamped` | FC attitude; bridge uses prefix `topic_prefix` (sim: `/<ns>/msp/...`) |
| Pub (bridge) | `/<ns>/[msp/]imu`, `/<ns>/[msp/]tof` | `Imu`, `LaserScan` | MSP telemetry at `rate_hz` (25 Hz) |
| Sub (estimator, stabilizer) | `/whycode_node/markers` or `/<ns>/whycon/markers` | `whycode_interfaces/MarkerArray` | Sensor-data QoS; per-drone topic produced by `drone_association` |
| Sub (estimator) | `/overhead_cam/depth_image`, `/overhead_cam/camera_info` | `Image`, `CameraInfo` | Only with `use_rgbd:=true` |
| Pub (estimator) | `/<ns>/state_estimate` | `nav_msgs/Odometry` | `publish_rate` (25 Hz), frame `map` |
| Pub (estimator) | `/<ns>/state_estimate/vision_ok` | `std_msgs/Bool` | WhyCon lock |
| Pub (estimator) | `/<ns>/state_estimate/accel_bias` | `geometry_msgs/Vector3Stamped` | |
| Sub (stabilizer) / Pub (mission, crossing test) | `/<ns>/setpoint` | `geometry_msgs/PoseStamped` | Position target |
| Sub (stabilizer) / Pub (formation) | `/<ns>/trajectory_ref` | `trajectory_msgs/MultiDOFJointTrajectoryPoint` | Position + velocity + accel feed-forward |
| Sub (stabilizer) / Pub (mission, formation) | `/<ns>/land` | `std_msgs/Empty` | Land request |
| Pub (stabilizer) | `/<ns>/flight_mode` | `std_msgs/String` | State machine (e.g. `WAIT_LOCK`) |
| Pub (stabilizer) | `/<ns>/outer_loop_debug` | `std_msgs/Float64MultiArray` | |
| Sub (monitor) | `/<ns>/ground_truth/odom` | `nav_msgs/Odometry` | Sim only, from Gazebo |
| Pub (monitor) | `/<ns>/state_estimate/error` | `geometry_msgs/Vector3Stamped` | Estimate minus ground truth |

### Parameters

| Node | Parameter | Meaning |
|---|---|---|
| state_estimator | `attitude_source` | `internal` (sim) / `fc` (hardware) |
| | `use_imu_accel`, `imu_includes_gravity` | accelerations in prediction |
| | `publish_rate` | output rate, default 25 Hz |
| | `predict_rate` | EKF prediction rate, default 25 Hz (0 = every IMU message) |
| | `camera_height`, `camera_x/y`, `marker_z_offset`, `tof_ground_offset` | geometry |
| | `whycon_std_xy/z`, `tof_std`, `sigma_a_xy/z`, `sigma_bias` | sensor / process noise |
| | `marker_match_radius`, `reacquire_after`, `reacquire_radius`, `vision_timeout` | vision health |
| | `use_whycon`, `use_rgbd`, `use_magnetometer`, `zero_fc_yaw_at_start` | sources |
| pluto_stabilizer | `target_x/y/z/yaw` | initial hover point |
| | `kp/ki/kd_xy`, `angle_scale_deg_per_rc`, `max_tilt_rc` | x/y gains → tilt |
| | `kp/ki_z`, `max_climb`, `max_descent`, `throttle_mode` | z: climb-rate request |
| | `kp_yaw`, `max_yaw_rc` | yaw (normally 0) |
| | `vision_loss_timeout`, `lock_settle_time`, `takeoff_speed`, `land_with_fc_command`, `land_timeout` | state machine |
| | `auto_takeoff`, `takeoff_ref_z`, `ff_timeout`, `use_ff_accel` | planner take-off and feed-forward |
| drone_association | `drone_namespaces`, `gate_threshold`, `assoc_std_xy/z`, `state_timeout` | marker assignment |
| swarm_formation_node | `formation` (line/circle), `circle_radius`, `drones`, `line_x/y/z`, `line_dir`, `delta` | geometry |
| | `wave`, `wave_amplitude` (0.25), `wave_period` (4.0), `wave_cycles` (3), `wave_wavelength` (0 = auto), `wave_revolutions` (1) | wave |
| | `drone_diagonal`, `e_track`, `e_loc`, `arena_half_x/y`, `marker_margin`, `drift_threshold`, `v_max/a_max/j_max` | planner limits |
| | `hold_s`, `land`, `csv_file` | run control |
| pluto_msp_bridge | `host`, `port`, `rate_hz`, `trim_roll/pitch`, `rc_timeout` | link |
| | `aux1`, `aux2`, `aux3` | flight modes (1000 / 1000 / 1500) |
| | `att_signs`, `acc_signs`, `gyro_signs`, `gyro_raw_per_dps` | MSP → ROS conversion |
| magis_fc_node | `use_ros_rc`, `ros_aux1/3`, `msp_port`, `mass`, `hover_pwm`, `rc_loss_timeout`, `crash_*` | emulator |
| trajectory_plotter | `drone_names`, `auto_discover`, `max_points`, `save_on_exit`, `output_dir`, `file_format` | plotting |

Config files: `config/sim_msp.yaml` (sim through the MSP path), `config/hardware.yaml` (real Pluto); both apply to every node via `/**`.

## Quickstart

Full run orders (terminal by terminal) are in the main [DETAILS.md §5](../DETAILS.md#5-running-it):

| Mode | Section | Entry point |
|---|---|---|
| Single drone, simulation | [§5.1](../DETAILS.md#51-single-drone-simulation) | `ros2 launch magis_ros_controller sim_pluto.launch.py` |
| Simulation through MSP | [§5.2](../DETAILS.md#52-simulation-through-the-hardware-msp-path) | `... sim_pluto.launch.py use_msp_bridge:=true` |
| Swarm simulation | [§5.3](../DETAILS.md#53-swarm-simulation) | `ros2 launch magis_ros_controller sim_swarm.launch.py n:=4` |
| Formation (line / circle / wave) | [§5.4](../DETAILS.md#54-swarm-formation-line--circle--wave) | `... sim_swarm.launch.py auto_takeoff:=false`, then `swarm_formation_node` |
| Real Pluto | [§5.5](../DETAILS.md#55-real-pluto) | nodes with `--params-file config/hardware.yaml` |

