# Running everything in Docker

This guide covers how to start the team's Docker container, build the workspace, run the Gazebo
simulation with any number of drones, and start the swarm formation code.
No Docker experience needed: section 1 explains the basics.

Tested in Docker on the `line_formation` branch: single drone (take-off, waypoint mission,
landing), 4-drone line / wave / circle and 6-drone line formation, all within ~6 cm of their slots.

---

## Contents
1. [Docker in 2 minutes (for beginners)](#1-docker-in-2-minutes-for-beginners)
2. [One-time setup](#2-one-time-setup)
3. [Every day: start, use, stop the container](#3-every-day-start-use-stop-the-container)
4. [Build the workspace](#4-build-the-workspace)
5. [Simulation with N drones](#5-simulation-with-n-drones)
6. [Swarm formation (line / circle / wave)](#6-swarm-formation-line--circle--wave)
7. [Single drone simulation](#7-single-drone-simulation)
8. [Troubleshooting](#8-troubleshooting)
9. [Cheat sheet](#9-cheat-sheet)

---

## 1. Docker in 2 minutes (for beginners)

| Word | What it means here |
|---|---|
| **Image** | A frozen, ready-made Linux system: Ubuntu 22.04 + ROS 2 Humble + Gazebo Harmonic + all Python libraries. Ours is called `drona_swarm:dev` (~6 GB). You download it once. |
| **Container** | A running copy of the image. Think of it as a lightweight virtual machine. Ours is called `drona_dev`. |
| **`docker compose`** | Reads `compose.yaml` (in this folder) so you don't have to type long `docker run ...` commands. It says which image to use, which folders to share, GPU, display, network, etc. |
| **Volume / mount** | A folder shared between your laptop and the container. **`~/pluto_ws` on the laptop = `/ws` in the container.** Edit code in VS Code on the laptop, it changes inside the container instantly (and the other way round). |
| **GHCR** | GitHub's Docker image storage. The team's prebuilt image lives at `ghcr.io/pluto-swarm-26/drona_swarm:dev`. |

Important things to understand:
- **Your code is NOT inside the image.** It stays in `~/pluto_ws/src` on your laptop and is mounted into the container. Deleting the container never deletes your code.
- **Anything you install inside the container (e.g. `pip install`) disappears when the container is *recreated*** (`docker compose down`, or `up --force-recreate`). It survives `docker compose stop`/`restart`. Permanent installs go in `docker/requirements-*.txt` and need a new image (section 8).
- You can open **as many terminals into the same container** as you want. That's how you run several ROS nodes in parallel.
- The prompt inside the container looks like `(docker-humble) dev:/ws$` so you always know where you are.

Workspace layout:
```
~/pluto_ws/                      (laptop)      =  /ws          (container)
├── src/                         this repo     =  /ws/src
│   ├── compose.yaml, docker/, scripts/        Docker setup
│   ├── magis_ros_controller/, pluto_control/  our packages
│   ├── whycode-ros2*/, world_setup/
│   └── pluto_ros2_package/      Drona's package (not in this repo; clone it, see 2.4)
└── build/ install/ log/         colcon output (created inside the container)
```

---

## 2. One-time setup

All commands in this section run **on the laptop** (normal terminal).

### 2.1 Install Docker (skip if `docker --version` works)
Follow `SETUP.md` steps for Docker, or in short:
```bash
curl -fsSL https://get.docker.com | sh
sudo usermod -aG docker $USER      # lets you run docker without sudo
# log out and log in again (or reboot), then check:
docker run --rm hello-world
```
NVIDIA GPU laptops also need the **NVIDIA Container Toolkit** (see `SETUP.md`), then:
```bash
sudo nvidia-ctk cdi generate --output=/var/run/cdi/nvidia.yaml
```

### 2.2 Log in to GitHub (`gh`) and download the image
The image is private, so Docker needs your GitHub login.
```bash
sudo apt install gh
gh auth login                    # GitHub.com -> HTTPS -> Yes -> Login with a web browser
gh auth refresh -h github.com -s read:packages
gh auth status                   # must say "Logged in"
```
Log Docker in to GHCR, pull the image, log out again:
```bash
# Ubuntu's old gh (2.4) has no "gh auth token", so the token is read from gh's config file:
grep oauth_token ~/.config/gh/hosts.yml | awk '{print $2}' \
  | docker login ghcr.io -u <your-github-username> --password-stdin
# (newer gh:  gh auth token | docker login ghcr.io -u <your-github-username> --password-stdin)

docker pull ghcr.io/pluto-swarm-26/drona_swarm:dev          # ~1.5 GB download
docker tag  ghcr.io/pluto-swarm-26/drona_swarm:dev drona_swarm:dev
docker logout ghcr.io
```

### 2.3 Create the `.env` file (tells compose where *this* workspace is)
`compose.yaml` was written for the layout `~/drona_ws/src/drona_swarm`. Our repo **is** `~/pluto_ws/src`,
so we override two paths. In `~/pluto_ws/src` create a file called `.env` (it is git-ignored, every
laptop has its own):
```bash
cd ~/pluto_ws/src
cat > .env <<EOF
WS_DIR=..
GZ_SIM_RESOURCE_PATH=/ws/src/sim/models:/ws/src/world_setup/drona_models
RENDER_GID=$(getent group render | cut -d: -f3)
VIDEO_GID=$(getent group video | cut -d: -f3)
EOF
docker compose config | grep -A1 "target: /ws$" -B1   # should show source: /home/<you>/pluto_ws
```

### 2.4 Drona's package
```bash
cd ~/pluto_ws/src
[ -d pluto_ros2_package ] || git clone https://github.com/DronaAviation/pluto_ros2_package.git
```

### 2.5 If you built on the laptop before
Old `build/ install/ log/` from a non-Docker build contain laptop paths and break the container build.
Move them away once (or delete them):
```bash
cd ~/pluto_ws && mv build build_host && mv install install_host && mv log log_host
```

---

## 3. Every day: start, use, stop the container

Always run `docker compose ...` from **`~/pluto_ws/src`** (where `compose.yaml` is).

```bash
cd ~/pluto_ws/src
xhost +local:docker            # allow GUI windows (Gazebo, RViz) from the container. Once per login.
docker compose up -d dev       # start the container in the background (takes 2 s)
docker compose exec dev bash   # open a terminal INSIDE the container
```
Open more terminals into the container: new laptop terminal tab, then `cd ~/pluto_ws/src && docker compose exec dev bash`.

| Command (on the laptop, in `~/pluto_ws/src`) | What it does |
|---|---|
| `docker compose up -d dev` | Start the container (creates it if needed) |
| `docker compose exec dev bash` | Open a shell inside it |
| `docker compose ps` | Is it running? |
| `docker compose stop` | Stop it, keep it (pip installs survive) |
| `docker compose down` | Stop and delete the container (code is safe, pip installs are lost) |
| `docker compose restart dev` | Restart (kills every leftover ROS / Gazebo process) |
| `docker compose logs dev` | Container output |
| `exit` (inside) | Leave the container shell; the container keeps running |

No NVIDIA GPU? Use the CPU service everywhere instead: `docker compose --profile cpu up -d dev-cpu` and `docker compose exec dev-cpu bash`.

### First time after the container is created: install `cvxpy`
The swarm line planner needs `cvxpy`, which the current team image does not include yet
(it's in `docker/requirements-dev.txt`, so the next image will have it). Until then, **inside the container**:
```bash
pip install --user -c /ws/src/drona_swarm/docker/constraints.txt cvxpy==1.5.4
```
Repeat only after `docker compose down` / recreate.

---

## 4. Build the workspace

Inside the container:
```bash
cd /ws
colcon build --symlink-install
source install/setup.bash
```
or just the shortcut **`cb`** (does all three). New shells source ROS and the workspace automatically.

`--symlink-install` means edits to Python files and launch files work **without rebuilding**.
Rebuild only after adding new files/nodes, changing `setup.py`, `package.xml`, C++ code or messages.

---

## 5. Simulation with N drones

Inside the container:
```bash
ros2 launch magis_ros_controller sim_swarm.launch.py n:=6
```
This opens Gazebo and starts, for every drone `pluto_1 ... pluto_{n}`: a gz bridge, the simulated
flight controller (`magis_fc_node`), `state_estimator` and `pluto_stabilizer`, plus one shared
WhyCon detector and `drone_association`. Drones take off and hold above their spawn point.

| Argument | Default | Meaning |
|---|---|---|
| `n` | 4 | Number of drones |
| `seed` | -1 (random) | Fixed number = same spawn layout every run, e.g. `seed:=7` |
| `auto_takeoff` | true | `false` = drones wait on the ground (`WAIT_LOCK`) for a planner, **use this for swarm formation** |
| `gui` | true | `false` = no Gazebo window (faster) |
| `controllers` | true | `false` = only Gazebo + drones, no estimator/controller |
| `target_z` | 0.8 | Hover height (m) for auto take-off |
| `x_range` / `y_range` / `min_separation` | 0.5 / 1.0 / 0.5 | Spawn box and spacing (m) |
| `msp_port` | 2323 | Drone i uses port 2323+i |

Examples:
```bash
ros2 launch magis_ros_controller sim_swarm.launch.py n:=4 seed:=7
ros2 launch magis_ros_controller sim_swarm.launch.py n:=6 seed:=7 auto_takeoff:=false gui:=false
```

Check the drones (second container terminal):
```bash
ros2 topic echo --once /pluto_1/flight_mode     # WAIT_LOCK = on the ground, ready for a planner
ros2 node list | wc -l                          # ~35 nodes for 6 drones
gz topic -e -t /stats -n 1 | grep real_time_factor   # ~1.0 is good, 0.1 means the sim is too slow
```
Stop: `Ctrl+C` in the launch terminal. If anything is left over: `docker compose restart dev` (on the laptop).

---

## 6. Swarm formation (line / circle / wave)

Two container terminals:

**Terminal 1**: drones waiting on the ground:
```bash
ros2 launch magis_ros_controller sim_swarm.launch.py n:=6 seed:=7 auto_takeoff:=false
```
**Terminal 2**: once every drone shows `WAIT_LOCK` (about 30-60 s; check with
`ros2 topic echo --once /pluto_1/flight_mode`):
```bash
# 4 drones, line (defaults)
ros2 run magis_ros_controller swarm_formation_node --ros-args -p use_sim_time:=true

# 6 drones: the default 60 cm gap doesn't fit in the camera view, use a lower, tighter line
ros2 run magis_ros_controller swarm_formation_node --ros-args -p use_sim_time:=true \
    -p line_z:=0.7 -p delta:=0.52 -p land:=true

# sine wave along the line / circle formation
ros2 run magis_ros_controller swarm_formation_node --ros-args -p use_sim_time:=true -p wave:=true
ros2 run magis_ros_controller swarm_formation_node --ros-args -p use_sim_time:=true \
    -p formation:=circle -p wave:=true
```
Useful parameters: `delta` (gap between drones, m), `line_dir` (`x`, `y` or degrees), `line_z` (height),
`hold_s` (seconds to hold the formation), `land` (land at the end), `csv_file:=/ws/run.csv` (log the run).
Full list and how the planner works: `DETAILS.md` section 8.1.

At the end it prints a **SWARM FORMATION REPORT**. A good run looks like:
```
Mission complete.
Case: SCP whole way ...; 9.0 s; re-plans 1, CAPT violations 0
Final distance from line slot ..., cm: pluto_1 3.6, pluto_2 1.6, pluto_3 5.2, ...
```
`Planner refused the mission: The line formation does not fit inside the arena` means the line is too
long for the camera view: lower `delta` or `line_z`, or use fewer drones.

---

## 7. Single drone simulation

Same commands as `DETAILS.md` section 4, each in its own container terminal:
```bash
ros2 launch magis_ros_controller sim_pluto.launch.py
ros2 run whycode whycode_node --ros-args -r __node:=whycode_node -p use_sim_time:=true   # see DETAILS.md §4 for all args
ros2 run magis_ros_controller state_estimator  --ros-args -p use_sim_time:=true -p use_rgbd:=false
ros2 run magis_ros_controller pluto_stabilizer --ros-args -p use_sim_time:=true
# drone takes off by itself (WAIT_LOCK -> TAKEOFF -> HOLD at 0.8 m), then fly a mission (lands at the end):
ros2 run magis_ros_controller mission_node --ros-args -p use_sim_time:=true \
  -p waypoints:="[0.0,0.0,1.0, 0.4,0.0,1.0, 0.4,0.6,1.0, 0.0,0.0,1.0]"
# optional: estimator error vs Gazebo ground truth every 2 s (should be ~1 cm)
ros2 run magis_ros_controller estimator_monitor --ros-args -p use_sim_time:=true
```
`mission_node` keeps running after `Mission complete` / `Landing`; stop it with `Ctrl+C`.

---

## 8. Troubleshooting

| Symptom | Fix |
|---|---|
| `permission denied ... docker.sock` | `sudo usermod -aG docker $USER`, then log out/in |
| `docker pull` says `denied` / `unauthorized` | Redo the GHCR login (2.2). Your GitHub account needs access to `pluto-swarm-26/drona_swarm`. |
| Container won't start: `open /usr/lib/x86_64-linux-gnu/libnvidia-...so...: no such file` | NVIDIA driver was updated. On the laptop: `sudo nvidia-ctk cdi generate --output=/var/run/cdi/nvidia.yaml` |
| Gazebo / RViz window doesn't open (`cannot open display`) | On the laptop: `xhost +local:docker`, then restart the program |
| `colcon` says `Duplicate package names` | Two folders with the same package name. Put an empty `COLCON_IGNORE` file in the one you don't want. |
| `colcon` errors about paths like `/home/<you>/pluto_ws/...` | Old laptop build. Delete or move `~/pluto_ws/build install log` (2.5) |
| `ModuleNotFoundError: No module named 'cvxpy'` | Section 3, install `cvxpy` |
| `rmw_create_node: failed to create domain` | Too many ROS nodes for CycloneDDS. `compose.yaml` raises the limit (`CYCLONEDDS_URI`); recreate the container: `docker compose up -d --force-recreate dev` |
| Sim very slow, drones drift tens of cm | Check `real_time_factor` (section 5). Close other heavy programs; make sure the container was created from the current `compose.yaml` (`OMP_NUM_THREADS=1`). `gui:=false` also helps. |
| Old nodes still running / weird duplicate nodes | `docker compose restart dev` |
| No NVIDIA GPU | Use `dev-cpu` (section 3) |

**Changing the image** (adding apt/pip packages permanently) is done by the environment owner:
edit `docker/Dockerfile` or `docker/requirements-*.txt`, `docker compose build dev`, then publish with
`scripts/publish_ghcr.sh` (see `SETUP.md`, "Afterwards"). Everyone else then re-runs the pull in 2.2
and `docker compose up -d --force-recreate dev`.

---

## 9. Cheat sheet

```bash
# laptop, ~/pluto_ws/src
xhost +local:docker
docker compose up -d dev
docker compose exec dev bash                 # as many as you need

# container
cb                                           # build + source
ros2 launch magis_ros_controller sim_swarm.launch.py n:=6 seed:=7 auto_takeoff:=false
ros2 run magis_ros_controller swarm_formation_node --ros-args -p use_sim_time:=true -p line_z:=0.7 -p delta:=0.52 -p land:=true

# laptop, when done
docker compose down
```
