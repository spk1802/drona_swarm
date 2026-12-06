#!/usr/bin/env bash
set -e
DX=${1:?usage: arena_calibrate.sh <dist_x_m> <dist_y_m> [out.yaml]}
DY=${2:?usage: arena_calibrate.sh <dist_x_m> <dist_y_m> [out.yaml]}
WS_SRC=/ws/src; [ -d /ws/src/drona_swarm/cam_testing ] && WS_SRC=/ws/src/drona_swarm
OUT=${3:-$WS_SRC/cam_testing/arena_calib.yaml}
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash

ros2 param set /whycode_node calib_dist_x "$DX"
ros2 param set /whycode_node calib_dist_y "$DY"
ros2 service call /whycode_node/set_calib_method whycode_interfaces/srv/SetCalibMethod "{method: 0}"
echo "Collecting calibration frames (keep markers still)..."
sleep 8
ros2 param set /whycode_node coords_method 2
ros2 service call /whycode_node/set_calib_path whycode_interfaces/srv/SetCalibPath "{action: 0, path: '$OUT'}"
echo "Saved $OUT. Next time: ros2 launch ... whycon_detect.launch.py params:=<arena params> calib:=$OUT"
