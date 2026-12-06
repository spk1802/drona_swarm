# vf-cbf-smc-secure: VF + CBF, sliding mode, virtual leader

Vector-field + CBF take-off and assembly, sliding-mode control on every drone, and a virtual-leader sine wave:
**Task 1** (line) and **Task 2** (turning ring). Gazebo simulation, and hardware under an overhead USB webcam.
The main code is in `drona_controller/` and `pluto_swarm_bridge/`.

## Run

From the repository root (see the [main README](../README.md) for requirements):

```bash
bash run.sh vf-cbf-smc-secure build      # once
bash run.sh vf-cbf-smc-secure shell
```

Inside the container. Each launch runs the whole mission and exits by itself; do not press Ctrl+C early, the
reports are written at the end:

```bash
ros2 launch drona_controller vf_cbf_smc.launch.py                  # Task 1: line + wave, 4 drones
ros2 launch drona_controller vf_cbf_smc.launch.py task:=2          # Task 2: turning ring + wave
ros2 launch drona_controller vf_cbf_smc.launch.py n:=6 seed:=-1    # more drones, random layout
ros2 launch drona_controller vf_cbf_smc.launch.py wind:=true       # with wind and a gust
ros2 launch drona_controller vf_cbf_smc.launch.py gui:=false rviz:=false
```

Results are written under `logs/`. All arguments: [DETAILS.md](DETAILS.md#simulation).
After editing code, run `cb` in the container. Before switching folder:
`bash run.sh vf-cbf-smc-secure down`.

Check out this folder on Linux: `drona_controller/world_setup/.../meshes` is a symbolic link, which a Windows
checkout turns into a plain file.

## Real drones

The calibration steps, pre-flight checks, flights and results are in [DETAILS.md](DETAILS.md#hardware).
Drones are listed in `pluto_swarm_bridge/config/drones.yaml`. Their Wi-Fi passwords go in
`pluto_swarm_bridge/config/ap_passwords.yaml`, which is not part of the repository. Every hardware mission setting
is in `drona_controller/config/swarm.yaml`.

The drones run the signed-MSP firmware: every link signs its frames with the team key. Put the key file at
`config/pluto_team_key` in this folder (`chmod 600`; git-ignored, never commit it), or point `$PLUTO_TEAM_KEY` at it.
The simulation needs none of this.

## More

| Document | Contents |
| -------- | -------- |
| [DETAILS.md](DETAILS.md) | Simulation arguments, hardware procedure, hardware results |
| [LOGGING.md](LOGGING.md) | What each run records |

Where those documents say to work in `~/drona_ws/src/drona_swarm`, or to use `docker compose`, use `run.sh` as
above instead. Paths inside the container are the same.
