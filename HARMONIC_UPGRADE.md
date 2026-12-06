# Upgrading to Gazebo Harmonic

`main` now uses **Gazebo Harmonic** (`gz sim`) instead of **Gazebo Fortress** (`ign gazebo`). ROS 2 Humble, Python, numpy and OpenCV stay the same. The image name stays `drona_swarm:dev`.

**To undo it** (env owner): the whole switch is one merge commit on `main`, and the tag `pre-harmonic` marks `main` just before it. `git revert -m 1 <merge commit>` undoes it without rewriting history.

## What changed

| | Before | After |
|---|---|---|
| Simulator | Gazebo Fortress, `ign gazebo` | Gazebo Harmonic 8, `gz sim` |
| ROS bridge | `ros-humble-ros-gz` | `ros-humble-ros-gzharmonic` (plus `actuator-msgs`, `vision-opencv`) |
| Model path variable | `IGN_GAZEBO_RESOURCE_PATH` | `GZ_SIM_RESOURCE_PATH` (`sim/models` and `world_setup/drona_models`) |
| Gazebo cache in the container | `~/.ignition` | `~/.gz` |
| New code | | `src/magis_ros_controller`, `src/pluto_control`, `src/whycode-ros2` (+ `-interfaces`), `world_setup/` (Pluto model and world) |

Everything runs inside the container as before. Don't install anything on your laptop.

## Getting it: everyone

On the laptop, in `~/drona_ws/src/drona_swarm`:

```bash
git checkout main
git pull --rebase
```

Then get the new image, in **one** of two ways:

- **Pull it** (once the env owner has published the Harmonic image to GHCR):

  ```bash
  gh auth token | docker login ghcr.io -u <your-gh-user> --password-stdin
  docker pull ghcr.io/pluto-swarm-26/drona_swarm:dev
  docker tag ghcr.io/pluto-swarm-26/drona_swarm:dev drona_swarm:dev
  docker logout ghcr.io
  ```

- **Build it yourself** (works right away, ~20 min): `docker compose build dev`

Then restart on it and enter the container:

```bash
docker compose up -d --force-recreate dev
docker compose exec dev bash
```

Inside the container (prompt shows `(docker-humble)`):

```bash
cb                                        # should end with "7 packages finished"
gz sim -r /ws/src/drona_swarm/world_setup/pluto_world.sdf
```

The drone is small (about 10 cm) and sits at the origin. To find it, right-click `pluto_drone_0` in the Entity Tree and choose **Move to**. See [DETAILS.md](DETAILS.md) for running the controllers and the WhyCon tracker.

Check it worked: `docker compose exec -T dev bash /ws/src/drona_swarm/scripts/check_env.sh` should show `PASS  Gazebo Harmonic (gz sim 8.x)` and end with "All checks passed."

From now on use `gz sim` wherever you used `ign gazebo`, and `GZ_SIM_RESOURCE_PATH` instead of `IGN_GAZEBO_RESOURCE_PATH`.

## If you have work on `simulation-whycon-setup` or `feature/adaptive-sensor-fusion`

`main` now contains that work, reorganised:

- The packages are now in `src/` (`src/magis_ros_controller`, `src/pluto_control`).
- whycode is no longer a git submodule. It's a normal folder with a small Humble patch (see `src/whycode-ros2/HUMBLE_PATCH.md`), because upstream only builds on ROS Jazzy.
- Personal names and emails were replaced with the team account.

Please continue from `main` rather than from those branches, and copy over any newer changes by hand. Before committing, set the team identity in your clone (SETUP.md Step 5b):

```bash
git config user.name "pluto-swarm-26"
git config user.email "353780892+pluto-swarm-26@users.noreply.github.com"
```

## Troubleshooting

| Problem | Fix |
|---|---|
| `Package 'magis_ros_controller' not found` after switching branch | Run `cb` again. Old build output still points at the previous folders. |
| `ign: command not found` or Gazebo commands from old notes fail | Use `gz sim ...`. |
| `check_env.sh` fails on "Gazebo Harmonic" | The container is on an old image: rebuild or pull it, then `docker compose up -d --force-recreate dev`. |
| `libEGL warning: failed to open /dev/dri/renderD128: Permission denied` | Harmless for the GUI (it still uses the NVIDIA GPU). Camera sensors may render slower; a fix is pending. |
| `CMake Error ... CMake 3.28.3 or higher is required` | You have an unpatched upstream whycode (e.g. from an old branch). Use the copy in `src/whycode-ros2` on this branch. |
