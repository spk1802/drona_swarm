# Drona PS: dev environment setup

Fresh Ubuntu laptop → working dev environment, one step after the other. Everything (ROS 2 Humble, Gazebo Harmonic, OpenCV) runs **inside a Docker container**, so every laptop and the Airlink PC run the same setup. VS Code is the editor; the code runs in the container.

**The flow:** Pre-check → 1 VS Code → 2 Docker → 3 GPU → 4 Display → 5 Repo + environment → 6 Open in VS Code → 7 Daily use → 8 Test without a drone → Afterwards

Steps 1–6 are once per laptop (~30–60 min). Step 7 is every day. **Afterwards** is how you stay in sync with the team.

## Before Step 1: check your laptop (2 min)

| Need | Minimum | Why |
|---|---|---|
| Free disk | **25 GB** (40 GB comfortable) | The dev image is 6.35 GB; build cache and the `deploy` image add several GB |
| RAM | 8 GB (16 GB recommended) | Gazebo with 4 drones plus RViz |
| OS | Ubuntu 24.04 (22.04 also fine) | The laptop only runs Docker + VS Code; ROS lives in the container |
| Internet | ~6 GB image pull (or ~40 min local build) | The ready-made environment comes from GHCR |
| NVIDIA driver (NVIDIA laptops only) | ≥ 570 | RTX 50-series needs it. No NVIDIA card is fine, Gazebo is just slower |
| sudo access | yes | To install VS Code and Docker |

```bash
df -h /          # "Avail" ≥ 25G
free -h          # "total" Mem ≥ 8G
lsb_release -ds  # Ubuntu 24.04 or 22.04
nvidia-smi       # NVIDIA only: Driver Version ≥ 570
```

Three words to know:

- **Image**: frozen snapshot of Ubuntu 22.04 + ROS + our tools, built from `docker/Dockerfile`.
- **Container**: a running copy of the image (ours is `drona_dev`). You can delete it any time.
- **Mount**: `~/drona_ws` on the laptop = `/ws` in the container. Same files, so code is never lost.

## Step 1: Install VS Code + Dev Containers

```bash
sudo snap install code --classic
code --version                                                # prints a version number
code --install-extension ms-vscode-remote.remote-containers   # Dev Containers
code --install-extension ms-azuretools.vscode-docker          # Docker view (optional)
```

Dev Containers lets VS Code work *inside* our container (Step 6), so autocomplete and the terminal see ROS 2 Humble. No snap? Download the `.deb` from code.visualstudio.com and run `sudo apt install ./code_*.deb`. (This is **VS Code**, not the Windows "Visual Studio".)

## Step 2: Install Docker Engine

```bash
sudo apt-get update && sudo apt-get install -y ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) stable" | sudo tee /etc/apt/sources.list.d/docker.list
sudo apt-get update
sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker $USER   # then log out and back in
docker run --rm hello-world     # "Hello from Docker!"
```

Engine, not Docker Desktop: Desktop runs inside a VM, which breaks GPU and network access to the drones. `usermod` lets you run `docker` without `sudo`.

**Shortcut:** `bash scripts/host_setup_ubuntu24.sh` does Steps 2–4 in one go (it also removes conflicting distro/snap Docker packages). It always installs the NVIDIA Container Toolkit; on a laptop without an NVIDIA GPU that's harmless. It needs the repo, so do Steps 5a and 5b first.

## Step 3: GPU in containers (NVIDIA only)

```bash
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -fsSL https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list
sudo apt-get update && sudo apt-get install -y nvidia-container-toolkit
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
docker run --rm --gpus all ubuntu:22.04 nvidia-smi   # prints your GPU
```

Containers can't see the GPU by default; without this, Gazebo renders on the CPU. No NVIDIA card? Skip to Step 4.

## Step 4: Let containers open windows (xhost)

```bash
grep -q 'xhost +local:docker' ~/.profile || echo 'xhost +local:docker >/dev/null 2>&1' >> ~/.profile
xhost +local:docker
```

Gazebo and RViz inside the container draw on your laptop's screen. The first line makes it survive reboots.

## Step 5: Get the repo and the environment (first time)

You need a GitHub account that has accepted the invite to `pluto-swarm-26/drona_swarm`. Two separate things come down: the **repo** (our code, via git) and the **environment** (the Docker image, via GHCR). The image has no code in it; the repo is mounted into the container.

**5a. Log in to GitHub (once)**

```bash
sudo apt-get install -y gh            # GitHub CLI
gh auth login                         # GitHub.com → HTTPS → Login with a web browser
gh auth refresh -s read:packages      # lets Docker pull our private image
gh auth setup-git                     # git uses this login, no passwords
```

**5b. Clone the repo and set the anonymous git identity**

```bash
mkdir -p ~/drona_ws/src && cd ~/drona_ws/src
git clone https://github.com/pluto-swarm-26/drona_swarm.git
cd drona_swarm
git config user.name "pluto-swarm-26"
git config user.email "353780892+pluto-swarm-26@users.noreply.github.com"
```

The two `git config` lines keep commits anonymous. They apply to this repo only (no `--global`), so every commit shows the org, not you. **Don't skip them.** Check with `git config user.email`.

**5c. Get the environment** (pick one)

| Way | Command | Time |
|---|---|---|
| Pull the ready image (recommended) | `bash scripts/bootstrap.sh --pull` | ~6 GB download |
| Build it yourself | `bash scripts/bootstrap.sh` | ~40 min |

Both end with "All checks passed." `bootstrap.sh` clones Drona's `pluto_ros2_package` next to ours, gets the image (pulls `ghcr.io/pluto-swarm-26/drona_swarm:dev` or builds it from `docker/Dockerfile`), starts the container, runs `colcon build`, and checks GPU, display and libraries. With `--pull` it first checks your `gh` login (and prints the exact fix if something's missing), logs in to GHCR with your gh token, pulls, and logs out again. Never commit a `.env` file (it's git-ignored).

The prebuilt image's user has ID 1000. Check with `id -u`; if yours isn't 1000, the script warns you, and you should use the build path instead so file ownership on `/ws` is right.

What's in the workspace (`~/drona_ws` on the laptop = `/ws` in the container):

```
~/drona_ws/
├── src/
│   ├── drona_swarm/          ← this repo: docker/, scripts/, config/, sim/, our packages (src/)
│   └── pluto_ros2_package/   ← Drona's, never edited (custom_msgs, plutodrone, plutoserver)
└── build/ install/ log/      ← colcon output, git-ignored
```

Drona's packages stay untouched so their updates pull cleanly and it's clear what's ours. Our own packages (Pluto model, Gazebo world, MSP client, vision, control) go in `drona_swarm/src/` (`magis_ros_controller`, `pluto_control`, plus a Humble-patched copy of the `whycode-ros2` tracker). Gazebo finds our models in `sim/models/` and `world_setup/drona_models/` through `GZ_SIM_RESOURCE_PATH`, which the image sets.

## Step 6: Open the code in VS Code (inside the container)

1. `Ctrl+Shift+P` → **Dev Containers: Attach to Running Container** → `drona_dev`. On the first-time warning, click **Got It**.
2. Open folder `/ws/src/drona_swarm`.
3. Install Python + Pylance with "Install in Container". Interpreter: `/usr/bin/python3`.
4. Next time: **File → Open Recent → [Container drona_swarm:dev]**.

The editor then runs where the code runs, so autocomplete and the terminal use Humble and the pinned libraries. Check: bottom-left shows `Container drona_swarm:dev (drona_dev)`.

If ROS imports are unresolved, add `.vscode/settings.json`:

```json
{
  "python.analysis.extraPaths": [
    "/opt/ros/humble/lib/python3.10/site-packages",
    "/opt/ros/humble/local/lib/python3.10/dist-packages",
    "/ws/install/custom_msgs/local/lib/python3.10/dist-packages"
  ]
}
```

## Step 7: Daily use

From `~/drona_ws/src/drona_swarm` on the laptop:

```bash
docker compose up -d dev        # start (also needed after every reboot)
docker compose exec dev bash    # terminal inside; prompt shows (docker-humble)
cb                              # inside: build the workspace and source it
docker compose stop             # end of day: pause, keeps the container
```

Or open VS Code (Step 6, "Open Recent") and use its terminal, which is already inside.

Optional shortcut, so `drona` starts and enters from anywhere:

```bash
echo "alias drona='docker compose -f ~/drona_ws/src/drona_swarm/compose.yaml up -d dev && docker compose -f ~/drona_ws/src/drona_swarm/compose.yaml exec dev bash'" >> ~/.bashrc
```

Rules:

- **Laptop:** `git`, `docker`, `code`. **Container:** `ros2`, `colcon`, `gz sim`.
- `stop` vs `down`: `down` deletes the container. `/ws` is safe, but hand-made `pip install`s and VS Code's in-container extensions are lost.
- New library? Don't `pip install` inside and don't edit `docker/` yourself. Ask the env owner (repo admin), who adds it to `docker/requirements-*.txt` or the Dockerfile and publishes a new image. You then get it with the "everyone else" steps under Afterwards.
- Group session on the router (teammates reading your topics)? Start with `docker compose -f compose.yaml -f compose.lan.yaml up -d dev` (sets `ROS_LOCALHOST_ONLY=0`, keeps `ROS_DOMAIN_ID=42`). Plain `docker compose up -d dev` goes back to localhost-only.
- Only source `/ws/install/setup.bash`. Never the nested `src/pluto_ros2_package/pluto_ros2_package/install/`: Drona committed a stale build there.

## Step 8: Test without a drone

```bash
bash scripts/test_pluto_pkg.sh   # on the laptop (or inside the container); ends with "All checks passed."
```

The script starts a fake Pluto (a local TCP server speaking the same MSP protocol), points Drona's `plutonode` at it, runs `plutoserver`, and publishes a `/drone_command` (throttle 1600, take-off). It checks that valid MSP frames, the throttle and the take-off command reach the "drone", and that the fake's telemetry comes back through `pluto_service`. No drone or Wi-Fi needed.

You're set up.

## Afterwards: keep the repo and environment in sync

**Every work session (code).** On the laptop, in `~/drona_ws/src/drona_swarm`:

```bash
git pull --rebase                                  # get teammates' changes
git diff --stat HEAD@{1} -- docker/                # empty = environment unchanged
docker compose up -d dev && docker compose exec dev bash
cb                                                 # inside: rebuild the workspace
```

Push your work:

```bash
git add -A && git commit -m "short message"
git pull --rebase && git push
```

`--rebase` keeps history linear. Pull before you push, commit small and often. Commits stay anonymous thanks to Step 5b.

**When the environment changes** (the `git diff` line above lists files under `docker/`):

Moving from Gazebo Fortress to Harmonic? See [HARMONIC_UPGRADE.md](HARMONIC_UPGRADE.md).

Only the env owner changes `docker/`. They rebuild and publish (needs `gh auth refresh -s write:packages`):

```bash
docker compose build dev
docker compose up -d --force-recreate dev          # publish checks the running container uses the new image
gh auth token | docker login ghcr.io -u <your-gh-user> --password-stdin
bash scripts/publish_ghcr.sh pluto-swarm-26        # runs check_env.sh, pushes :dev and :dev-YYYYMMDD
docker logout ghcr.io
```

Everyone else pulls the new image, retags it and restarts on it:

```bash
gh auth token | docker login ghcr.io -u <your-gh-user> --password-stdin
docker pull ghcr.io/pluto-swarm-26/drona_swarm:dev
docker tag ghcr.io/pluto-swarm-26/drona_swarm:dev drona_swarm:dev
docker logout ghcr.io
docker compose up -d --force-recreate dev
```

A running container keeps the old image until it's recreated. Each publish also leaves a dated tag (`:dev-YYYYMMDD`) to roll back to. Log out of `ghcr.io` afterwards: Docker stores the login token unencrypted.

**Drona's package** (rarely): `cd ~/drona_ws/src/pluto_ros2_package && git pull`, then `cb` in the container.

Everything below is reference.

---

## Frozen versions

| Layer | Choice | Why |
|---|---|---|
| Container OS | Ubuntu 22.04, `ros:humble-ros-base-jammy` | Humble's platform; Drona's ROS2_Tutorial26 targets exactly this |
| ROS 2 | **Humble** | Drona's tutorial is Humble-only. `pluto_ros2_package` builds fine on it |
| Python | 3.10 (system) | No venv/conda inside: rclpy only works with `/usr/bin/python3` |
| Simulator | **Gazebo Harmonic** (`gz-harmonic` from the OSRF repo, `ros-humble-ros-gzharmonic`, `gz sim`) | Needed by the Pluto model (MulticopterMotorModel, `actuator_msgs`); Humble's default Fortress is too old |
| DDS | CycloneDDS, `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=42` | Stops cross-talk with other teams on shared Wi-Fi or on Airlink. Baked into the image, also set by `compose.yaml` |
| numpy / scipy | 1.26.4 (pinned < 2) / 1.11.4 | Humble's cv_bridge and tf_transformations break on numpy 2 |
| OpenCV | `opencv-contrib-python` **4.10.0.84** (headless on deploy) | Needs ≥ 4.7 for `cv2.aruco.ArucoDetector`. Apt's 4.5.4 has the old API |
| Drone I/O | Our own multi-socket MSP client (to be written) | `plutonode` has one hardcoded IP. `plutocontrol 2.0.0` is installed for bench tests only |

The env owner always pip-installs with `-c docker/constraints.txt` so numpy stays 1.x.

Note: **neither "External Positioning" repo has any vision code.** `eyantra_drone` is ROS 1 Kinetic control plus the onboard Lewei camera. `dagger` is a plain Python MSP library. The camera localisation stack (ArUco + calibration + mapping to the arena frame) is ours to write.

## Sharing the environment

| Way | Command | When |
|---|---|---|
| GHCR (default) | First time: Step 5c with `--pull`. Updates: see Afterwards | Normal team use; likely for Airlink |
| Rebuild from the repo | `bash scripts/bootstrap.sh` | Testing Dockerfile changes, or no package access |
| File | `docker save drona_swarm:dev \| gzip > dev.tar.gz`; other side `docker load < dev.tar.gz` | Pendrive / Drive, no account |

The dev image does **not** contain our code (it's mounted). The `deploy` image (for Airlink) bakes it in:

```bash
docker compose --profile deploy build deploy        # headless, code baked in
docker save drona_swarm:deploy | gzip > drona_swarm_deploy.tar.gz
```

Drone IPs and camera calibration are mounted from `config/`, so they can change without a rebuild. Its default command (`swarm_bringup hardware.launch.py`) will exist once we write that package. Keep images with code private until after 5 Dec.

## Questions for the organisers (Discord, before 16 Nov)

1. Is the Airlink test PC **x86_64 or ARM**? Does it have a GPU? (Decides whether we need a multi-arch build.)
2. How does the external camera reach our container: a USB `/dev/videoN`, an RTSP/HTTP stream, or a ROS 2 image topic? What resolution/fps, and what lens?
3. Can we stick **ArUco markers** on top of the Pluto drones? Which size, and where is the camera mounted (height above the arena)?
4. Can we pass flags to `docker run` (`--network host`, `--device`)? Or do we ship a compose file?
5. What are the arena dimensions and the drone IPs? Is it the same router network as the camera PC?

## If something goes wrong

| What you see | Fix |
|---|---|
| `code: command not found` | Re-run Step 1, or log out and back in after the snap install |
| `permission denied … docker.sock` | Log out and back in after installing Docker (or `newgrp docker`) |
| `service "dev" is not running` | `docker compose up -d dev` |
| `no configuration file provided` | `cd ~/drona_ws/src/drona_swarm` first |
| VS Code doesn't list `drona_dev` | Container not running: `docker compose up -d dev` |
| Gazebo window won't open / `cannot open display` | Laptop: `xhost +local:docker`. On Wayland, if it still fails, log in with "Ubuntu on Xorg" (gear icon at login) |
| Gazebo very slow | NVIDIA laptop: `glxinfo -B` inside should name NVIDIA; if not, redo Step 3 and check the BIOS GPU mode (Hybrid or dGPU). No NVIDIA: `gz sim -r shapes.sdf --render-engine ogre` |
| `could not select device driver "nvidia"` | NVIDIA laptop: redo Step 3. No NVIDIA GPU: use the CPU service, `docker compose --profile cpu up -d dev-cpu`, then `docker compose exec dev-cpu bash` |
| `--pull` says gh not logged in / missing scope | Run the command it prints (e.g. `gh auth refresh -s read:packages`) |
| `gh auth refresh` says it received credentials for a different account | Your GitHub username changed; log in again: `gh auth login -h github.com -s read:packages` |
| `docker pull` denied / not found | You haven't accepted the repo invite yet (check your email or github.com/notifications) |
| `ros2: command not found` / prompt shows `jazzy` | You're on the laptop; enter the container |
| Container still on old image after rebuild/pull | `docker compose up -d --force-recreate dev` |
| Teammates can't see topics over the router | Start with `docker compose -f compose.yaml -f compose.lan.yaml up -d dev` |
| `ros2 topic list` doesn't show nodes from another terminal | Both terminals must be inside the container (`docker compose exec dev bash`) |
| numpy got upgraded / `cv_bridge` crashes | Someone ran `pip install` inside. `docker compose up -d --force-recreate dev` resets it; ask the env owner to add the library properly |
| Gazebo crashes at start (`Address already in use`) | A stale Gazebo is running: `pkill -f "gz sim"` |
| Files in `~/drona_ws` owned by root or another user | Your UID isn't 1000 and you used `--pull`. `sudo chown -R $USER: ~/drona_ws`, then `bash scripts/bootstrap.sh` (build path) |
| Disk full | `docker system df`, then `docker system prune` |
| VS Code Docker view: `/root` permission denied | Normal (the container runs as user `dev`); the workspace is `/ws` |
