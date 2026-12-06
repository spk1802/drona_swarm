# `tester` — Dynamic Swarm Trajectory Plotter

`tester` is a ROS 2 Python package for real-time 2D/3D trajectory visualization, state estimation comparison, and batch plot generation for a variable-sized drone swarm (up to 10 drones).

It compares three streams per drone in real time:
1. **Ground Truth** (`nav_msgs/msg/Odometry`)
2. **State Estimate** (`nav_msgs/msg/Odometry`)
3. **Trajectory Reference** (`trajectory_msgs/msg/MultiDOFJointTrajectoryPoint`)

---

## Key Features

* **Zero Pre-Allocated Topics (Dynamic Discovery):** Starts with zero subscriptions and scans the ROS 2 graph every second. It only subscribes to `/<drone_prefix><id>/...` topics that have active publishers.
* **High-Frequency Swarm Support (1 to 10 Drones):** Uses a `MultiThreadedExecutor`, `ReentrantCallbackGroup`, bounded ring buffers (`collections.deque`), and in-place Matplotlib artist updates (`set_data` / `set_data_3d`) to handle up to 30 concurrent high-rate topics without freezing the UI.
* **Interactive Drone Switching:** View the entire swarm's spatial trajectories simultaneously on the right panel while toggling individual drones' 2D position ($X, Y, Z$) and velocity ($V_x, V_y, V_z$) curves on the left panels using keyboard hotkeys.
* **Automatic 2D Fallback:** Automatically detects if `mpl_toolkits.mplot3d` is unavailable (e.g., due to an `apt`/`pip` Matplotlib version conflict) and falls back to a 2D Top-Down ($X$-$Y$) spatial plot instead of crashing.
* **Batch & Adaptive Plot Exporting:** Saves high-DPI snapshots on demand or automatically upon exit, including individual comparison plots for each active drone, an adaptively sized $R \times C$ subplot grid, and a combined 3D swarm plot.

---

## Subscribed Topics

For each actively publishing drone `<drone_name>` (e.g., `pluto_1`, `pluto_2`, ..., `pluto_10`), the node subscribes to:

| Topic | Message Type | Description |
| :--- | :--- | :--- |
| `/<drone_name>/ground_truth/odom` | `nav_msgs/msg/Odometry` | Ground truth pose (`pose.pose.position`) and linear twist (`twist.twist.linear`). |
| `/<drone_name>/state_estimate` | `nav_msgs/msg/Odometry` | Estimated pose (`pose.pose.position`) and linear twist (`twist.twist.linear`). |
| `/<drone_name>/trajectory_ref` | `trajectory_msgs/msg/MultiDOFJointTrajectoryPoint` | Desired reference position (`transforms[0].translation`) and velocity (`velocities[0].linear`). |

*Note: Because `MultiDOFJointTrajectoryPoint` does not carry a `std_msgs/msg/Header` timestamp, all incoming messages are timestamped using the ROS 2 node clock upon receipt (`get_clock().now()`) relative to the first message received.*

---

## Parameters

All parameters can be passed via `--ros-args -p <param>:=<value>` or a launch file:

| Parameter | Type | Default | Description |
| :--- | :--- | :--- | :--- |
| `drone_prefix` | `string` | `'pluto_'` | Namespace prefix used to auto-discover active drones on the ROS 2 graph. |
| `max_points` | `int` | `5000` | Maximum number of data points retained per stream per drone in the ring buffer. |
| `plot_stride` | `int` | `2` | Downsampling stride for live GUI rendering (plots every $N$-th point). Saved figures export the full buffer. |
| `save_on_exit` | `bool` | `True` | Automatically generate and save all plots when the plot window is closed or `Ctrl+C` is pressed. |
| `output_dir` | `string` | `'./plots'` | Directory where exported plots are saved (created automatically if it does not exist). |
| `file_format` | `string` | `'png'` | Output image format (`'png'`, `'pdf'`, `'svg'`). |
| `dpi` | `int` | `300` | Resolution (dots per inch) for saved figures. |

---

## Installation & Build

### 1. Package Configuration

Ensure `package.xml` in `/ws/src/tester/` includes the required runtime dependencies:

```xml
<exec_depend>rclpy</exec_depend>
<exec_depend>nav_msgs</exec_depend>
<exec_depend>trajectory_msgs</exec_depend>
<exec_depend>python3-matplotlib</exec_depend>
```

Ensure `setup.py` registers the `trajectory_plotter` console script entry point:

```python
entry_points={
    'console_scripts': [
        'trajectory_plotter = tester.trajectory_plotter:main',
    ],
},
```

### 2. Building the Package

Inside the `drona_dev` container:

```bash
cd /ws
colcon build --symlink-install --packages-select tester
source install/setup.bash
```
*(Or use the container's built-in `cb` alias.)*

---

## Usage

### Basic Run (Auto-Discovery)
Start the node before or after launching your simulation or hardware nodes:

```bash
ros2 run tester trajectory_plotter
```

### Customizing Parameters via CLI

* **Export vector PDFs to a custom directory:**
  ```bash
  ros2 run tester trajectory_plotter --ros-args \
    -p output_dir:=/ws/logs/plots \
    -p file_format:=pdf
  ```

* **High-rate flight tuning (increase buffer size and live stride):**
  ```bash
  ros2 run tester trajectory_plotter --ros-args \
    -p max_points:=15000 \
    -p plot_stride:=5
  ```

* **Disable auto-save on exit:**
  ```bash
  ros2 run tester trajectory_plotter --ros-args -p save_on_exit:=False
  ```

---

## Interactive Window Controls

While the Matplotlib window is focused, use the following keyboard shortcuts:

| Key | Action |
| :--- | :--- |
| **`1` – `9`** | Select discovered drone **1 through 9** directly for the 2D Position/Velocity plots. |
| **`0`** | Select the **10th** discovered drone directly. |
| **`n`** | Cycle to the **next** discovered drone. |
| **`b`** | Cycle to the **previous** (back) discovered drone. |
| **`p`** | Save a timestamped snapshot of the **current window view** (`snapshot_<drone>_<timestamp>.<ext>`). |
| **`a`** | Batch-save **all** figures immediately (`<drone>_<timestamp>`, `swarm_grid_<N>drones_<timestamp>`, and `swarm_combined_<N>drones_<timestamp>`). |
| **`s`** | Open Matplotlib's native file-save dialog. |

---

## Saved Output Files

When pressing **`a`** or exiting the node (with `save_on_exit:=True`), the node writes the following files to `output_dir`:

1. **Per-Drone Detailed Comparison (`<drone_name>_<YYYYMMDD_HHMMSS>.<ext>`):**
   Generated for every drone that recorded data. Contains 6 time-series subplots ($X, Y, Z, V_x, V_y, V_z$) and 1 spatial trajectory plot comparing Ground Truth (solid green), Estimate (dashed blue), and Reference (dotted red).
2. **Adaptive Swarm Grid (`swarm_grid_<N>drones_<YYYYMMDD_HHMMSS>.<ext>`):**
   *(Generated when $N > 1$)* An automatically sized $1 \times N$ or $2 \times \lceil N/2 \rceil$ grid displaying each active drone's spatial trajectory in its own subplot without empty placeholder panels.
3. **Combined Swarm Trajectory (`swarm_combined_<N>drones_<YYYYMMDD_HHMMSS>.<ext>`):**
   *(Generated when $N > 1$)* A single spatial plot overlaying all active drones color-coded by drone ID and line-styled by stream (Solid = Ground Truth, Dashed = Estimate, Dotted = Reference).

---

## Troubleshooting

### `UserWarning: Unable to import Axes3D` / `KeyError: '3d'`
* **Cause:** Both the Ubuntu `apt` package (`python3-matplotlib` in `/usr/lib/python3/dist-packages`, pulled in by `ros-humble-desktop`) and a `pip` package (`matplotlib` in `/usr/local/lib/python3.10/dist-packages`, pulled in by `requirements-dev.txt`) are installed simultaneously, breaking the `mpl_toolkits.mplot3d` namespace import.
* **Behavior:** `trajectory_plotter` catches this conflict automatically and falls back to a 2D Top-Down ($X$-$Y$) spatial trajectory view so the node still runs.
* **Permanent Fix:**
  1. In a running container, remove the conflicting `pip` package:
     ```bash
     sudo pip3 uninstall -y matplotlib
     ```
  2. Remove `matplotlib==3.8.4` from `docker/requirements-dev.txt` before running `docker compose build dev` so future container builds use the clean system package.

### Changes to `trajectory_plotter.py` Are Not Taking Effect
* **Cause:** A previous `colcon build` (without `--symlink-install`) created a static file copy in `/ws/build/tester/tester/trajectory_plotter.py`, which `setuptools` will not overwrite with a symlink until the build directory is cleaned.
* **Fix:**
  ```bash
  rm -rf /ws/build/tester /ws/install/tester
  colcon build --symlink-install --packages-select tester
  source /ws/install/setup.bash
  ```