# world_setup

Gazebo Harmonic world, Pluto drone model and reference material shared by the swarm stack (ROS 2 Humble). `world_setup/` itself is **not** a colcon package: the [magis_ros_controller](../magis_ros_controller/README.md) launch files read `pluto_world.sdf` and `drona_models/pluto_drone/pluto.urdf.xacro` straight from the source tree. It contains no ROS package.

| Path | Contents |
|---|---|
| `pluto_world.sdf` | World `pluto_world`: floor, lighting and an overhead RGB-D camera 3.0 m up looking down (`overhead_rgbd`, Gazebo topic `overhead_cam`, horizontal FOV 1.21126 rad) |
| `drona_models/pluto_drone/` | Pluto 1.2 model: `pluto.urdf.xacro` (+ `pluto_core`, `pluto_sensors`, `pluto_plugins` xacros, args `namespace` and `marker_id`), `model.sdf`, `model.config`, meshes. `meshes/whycode/` holds one textured disc per WhyCode ID |
| `whycode_marker/` | WhyCode marker SVGs, IDs 1..18 (7 bits). `scripts/gen_whycode_meshes.py` turns them into `drona_models/pluto_drone/meshes/whycode/` |
| `whycon_mark.sdf` | WhyCon marker model |
| `planning/` | Offline formation planner prototypes (`takeoff_sim/`, source of `magis_ros_controller/planner/`) |
| `Pluto.py`, `pluto_1_2/` | Earlier MSP comms and CAD (reference) |

## Dependencies & Build

The assets need no build. To use them: `gz sim` (Gazebo Harmonic), `ros_gz_sim` (`create`), `ros_gz_bridge`, `xacro`, `actuator_msgs`.

## Flight Controller / Bridge Setup

Running the world by hand:

```bash
export GZ_SIM_RESOURCE_PATH=$PWD/world_setup/drona_models:$GZ_SIM_RESOURCE_PATH   # from the repo root
export GZ_IP=127.0.0.1 IGN_IP=127.0.0.1
gz sim -r world_setup/pluto_world.sdf
```

`GZ_SIM_RESOURCE_PATH` must contain `world_setup/drona_models` (the container image also adds `sim/models/`). Drones are spawned per namespace from the xacro (`xacro pluto.urdf.xacro namespace:=pluto_N marker_id:=<1..18>`). `sim_swarm.launch.py` gives `pluto_N` WhyCode ID `N`, so `marker.id` in `/whycode_node/markers` names the drone (whycode `identify: True`, `id_bits: 7`). No MSP or PX4 setup here: the simulated FC and MSP bridge are in `magis_ros_controller` / `magis_controller_cpp`.

## ROS 2 Interface

Gazebo topics bridged to ROS 2 (by `magis_ros_controller/launch/spawn_pluto.launch.py`):

| Direction | Name | Type | QoS / Notes |
|---|---|---|---|
| Pub (gz -> ROS) | `/clock` | `rosgraph_msgs/Clock` | Bridge once per world |
| Pub (gz -> ROS) | `/overhead_cam/image` | `sensor_msgs/Image` | Shared overhead camera |
| Pub (gz -> ROS) | `/overhead_cam/camera_info` | `sensor_msgs/CameraInfo` | |
| Pub (gz -> ROS) | `/<ns>/imu` | `sensor_msgs/Imu` | Per drone |
| Pub (gz -> ROS) | `/<ns>/magnetic_field` | `sensor_msgs/MagneticField` | |
| Pub (gz -> ROS) | `/<ns>/air_pressure` | `sensor_msgs/FluidPressure` | |
| Pub (gz -> ROS) | `/<ns>/tof` | `sensor_msgs/LaserScan` | Downward ToF |
| Pub (gz -> ROS) | `/<ns>/odom` (remapped to `/<ns>/ground_truth/odom`) | `nav_msgs/Odometry` | Ground truth, evaluation only |
| Sub (ROS -> gz) | `/<ns>/command/motor_speed` | `actuator_msgs/Actuators` | Motor speeds from the FC emulator |


## Quickstart

Single drone into a running world:

```bash
gz sim -r world_setup/pluto_world.sdf     # with GZ_SIM_RESOURCE_PATH set as above
ros2 launch magis_ros_controller spawn_pluto.launch.py ns:=pluto_1 x:=0.0 y:=0.0
```

Multi-drone (namespaced, extra drones must not re-bridge `/clock` and the camera):

```bash
ros2 launch magis_ros_controller spawn_pluto.launch.py ns:=pluto_2 x:=0.4  y:=0.5 marker_id:=2 bridge_shared:=false
ros2 launch magis_ros_controller spawn_pluto.launch.py ns:=pluto_3 x:=-0.4 y:=0.5 marker_id:=3 bridge_shared:=false
```

Or let one launch file do everything: `ros2 launch magis_ros_controller sim_swarm.launch.py n:=4`.
