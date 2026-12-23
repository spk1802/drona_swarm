# drona_swarm: VF + CBF, sliding-mode control, virtual leader

Formation control for a swarm of Pluto 1.2 nano-drones, in ROS 2 Humble:

- **Take-off and assembly:** a vector field (VF) steers each drone to its slot, and control barrier functions
  (CBF) keep the drones apart.
- **Tracking:** a sliding-mode controller (SMC) runs on every drone.
- **Mission:** a virtual leader moves the whole formation through a travelling sine wave.
  - **Task 1:** drones in a line.
  - **Task 2:** drones in a turning ring.

It runs both in Gazebo Harmonic simulation and on real drones, which are tracked by an overhead USB webcam and
WhyCode markers. Everything runs inside Docker.

## Videos

Flights on real drones in the arena:

| Video | Length | What it shows |
| ----- | ------ | ------------- |
| [Task 1](videos/Task_1.mp4) | 1:20 | Line formation flying the travelling wave |
| [Task 2](videos/Task_2.mp4) | 1:57 | Turning ring formation with the wave |

Click a link, and GitHub plays the video on the file page.

## Contents

- [Videos](#videos)
- [Repository layout](#repository-layout)
- [Requirements](#requirements)
- [Setup](#setup)
- [Simulation](#simulation)
- [Real drones](#real-drones)
- [Documentation](#documentation)

## Repository layout

| Path | What it is |
| ---- | ---------- |
| `drona_controller/` | **Main package:** VF + CBF assembly, SMC, virtual leader, launch files for simulation and hardware |
| `pluto_swarm_bridge/` | **Main package:** link to the real drones over Wi-Fi (signed MSP), drone list and Wi-Fi setup |
| `cam_testing/` | Overhead webcam driver, lens and arena calibration, marker localisation |
| `whycode-ros2/`, `whycode-ros2-interfaces/` | WhyCode marker detection |
| `magis_ros_controller/`, `pluto_control/` | Lower-level Pluto control packages |
| `world_setup/`, `sim/models/` | Gazebo worlds and drone models |
| `tester/` | Test package |
| `config/` | Where the team key goes for real flights (empty otherwise) |
| `docker/`, `compose.yaml` | Docker image and container setup |
| `scripts/` | Host setup, environment check, plotting tools |
| `logs/`, `docs/results/` | Recorded runs and results |
| `videos/` | Task 1 and Task 2 flight videos |

## Requirements

- Ubuntu 22.04 or 24.04 with Git and Docker
- About 25 GB of free disk space (the Docker image is about 6 GB)
- Optional: an NVIDIA GPU (driver 570 or later) with the NVIDIA Container Toolkit. Without one, Gazebo still runs,
  only more slowly.

If Docker is not installed yet, `scripts/host_setup_ubuntu24.sh` installs it (it uses sudo; log out and back in
afterwards). [SETUP.md](SETUP.md) walks through the full setup step by step.

## Setup

`compose.yaml` mounts the workspace two levels above this repository at `/ws` in the container. Clone the
repository into `~/drona_ws/src/drona_swarm`, and Drona Aviation's `pluto_ros2_package` next to it:

```bash
mkdir -p ~/drona_ws/src && cd ~/drona_ws/src
git clone https://github.com/spk1802/drona_swarm.git
git clone https://github.com/DronaAviation/pluto_ros2_package.git
cd drona_swarm
```

Clone on Linux: `drona_controller/world_setup/.../meshes` is a symbolic link, and a Windows checkout turns it into a plain file.

Build the image once. This takes about 40 minutes:

```bash
docker compose build dev
```

Start the container, open a shell in it, and build the workspace:

```bash
xhost +local:docker                              # lets Gazebo and RViz open windows
docker compose up -d dev
docker compose exec dev bash

# inside the container:
cb                                               # colcon build + source; run it again after every edit
```

**No NVIDIA GPU:** use the `dev-cpu` service instead:
`docker compose --profile cpu up -d dev-cpu && docker compose exec dev-cpu bash`.

**To stop:** run `docker compose down`. Your code and the build output live in `~/drona_ws`, so they stay.

## Simulation

Run these inside the container. Each launch runs the whole mission: Gazebo opens, the drones take off, assemble,
fly the wave, land, and the launch exits by itself. Don't press Ctrl+C early, because the reports are written at
the end.

```bash
ros2 launch drona_controller vf_cbf_smc.launch.py                  # Task 1: line + wave, 4 drones
ros2 launch drona_controller vf_cbf_smc.launch.py task:=2          # Task 2: turning ring + wave
ros2 launch drona_controller vf_cbf_smc.launch.py n:=6 seed:=-1    # 6 drones, random spawn layout
ros2 launch drona_controller vf_cbf_smc.launch.py wind:=true       # steady wind + a gust on pluto_1
ros2 launch drona_controller vf_cbf_smc.launch.py gui:=false rviz:=false   # no windows, faster
```

| Argument | Default | Meaning |
| -------- | ------- | ------- |
| `task` | 1 | 1 = line, 2 = ring |
| `n` | 4 | number of drones |
| `seed` | 7 | spawn layout; -1 = random each run |
| `gui`, `rviz` | true | false = no Gazebo or RViz window |
| `wind` | false | true = wind + gust on pluto_1 |
| `line_z`, `delta` | 0.9, 0.6 | formation height and neighbour spacing (m) |
| `wave_amplitude`, `wave_period` | 0.25, 6.2 | wave size (m) and period (s) |
| `circle_period` | 30 | Task 2: seconds per ring lap, 0 = static ring |

Results go to `logs/task<1|2>_ours_vf_cbf_n<N>_<date>_<time>/`: `vf_cbf_report.txt`, `wave_report.txt`, CSV
files and a ROS bag. [LOGGING.md](LOGGING.md) explains what each run records.

## Real drones

You don't need anything in this section for the simulation.

- **Drones:** listed in `pluto_swarm_bridge/config/drones.yaml` (router IP, trims, WhyCode marker ID).
- **Mission settings:** all in `drona_controller/config/swarm.yaml`.
- **Wi-Fi passwords:** go in `pluto_swarm_bridge/config/ap_passwords.yaml`. This file is git-ignored; never
  commit it.
- **Team key:** the drones run signed-MSP firmware, and every link signs its frames with the team key. Put the key
  file at `config/pluto_team_key` (`chmod 600`; git-ignored, never commit it), or point `$PLUTO_TEAM_KEY` at it.

The calibration steps, pre-flight checks, single-drone and swarm flights, and the hardware results are in
[DETAILS.md](DETAILS.md#hardware). For example, a four-drone Task 1 flight:

```bash
ros2 launch drona_controller hw_swarm_task1.launch.py drones:="pluto_2 pluto_4 pluto_5 pluto_7"
```

## Documentation

| Document | Contents |
| -------- | -------- |
| [DETAILS.md](DETAILS.md) | All simulation arguments, the hardware procedure and results, troubleshooting |
| [SETUP.md](SETUP.md) | From a fresh Ubuntu laptop to a working environment |
| [DOCKER.md](DOCKER.md) | Docker basics, daily use, troubleshooting |
| [LOGGING.md](LOGGING.md) | What each run records |
| [HARMONIC_UPGRADE.md](HARMONIC_UPGRADE.md) | Notes on the move to Gazebo Harmonic |
| [cam_testing/README.md](cam_testing/README.md) | Webcam and arena calibration |
