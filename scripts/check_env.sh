#!/usr/bin/env bash
FAILS=0
pass() { echo "PASS  $1"; }
fail() { echo "FAIL  $1  ->  $2"; FAILS=$((FAILS+1)); }
warn() { echo "WARN  $1"; }

[ "$ROS_DISTRO" = humble ] || { echo "FAIL  ROS_DISTRO='$ROS_DISTRO' (expected humble)"; exit 1; }
WANT_OS=22.04; WANT_PY=3.10
source /opt/ros/$ROS_DISTRO/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash

grep -q "VERSION_ID=\"$WANT_OS\"" /etc/os-release && pass "Ubuntu $WANT_OS (container)" || fail "Ubuntu $WANT_OS" "wrong base image"
pass "ROS 2 $ROS_DISTRO"
[ "$RMW_IMPLEMENTATION" = rmw_cyclonedds_cpp ] && pass "RMW = CycloneDDS" || fail "RMW" "check compose.yaml environment"
[ "$ROS_LOCALHOST_ONLY" = 1 ] && pass "ROS_LOCALHOST_ONLY=1" || fail "ROS_LOCALHOST_ONLY" "check compose.yaml environment"

WANT_PY=$WANT_PY python3 - <<'EOF' && pass "Python libs (numpy 1.x, cv2>=4.7 with aruco, scipy, plutocontrol)" || fail "Python libs" "pip3 install -c /ws/src/drona_swarm/docker/constraints.txt -r /ws/src/drona_swarm/docker/requirements-dev.txt"
import os, sys, numpy, cv2, scipy, yaml, rclpy, plutocontrol
assert "%d.%d" % sys.version_info[:2] == os.environ["WANT_PY"], sys.version
assert int(numpy.__version__.split('.')[0]) < 2, numpy.__version__
assert tuple(map(int, cv2.__version__.split('.')[:2])) >= (4, 7), cv2.__version__
cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
print(f"      python {sys.version.split()[0]}, numpy {numpy.__version__}, cv2 {cv2.__version__}, scipy {scipy.__version__}")
EOF

python3 -c "import cv_bridge, numpy as np; cv_bridge.CvBridge().cv2_to_imgmsg(np.zeros((4,4,3),np.uint8),'bgr8')" 2>/dev/null \
    && pass "cv_bridge works with this numpy" || fail "cv_bridge" "numpy/OpenCV mismatch; check constraints.txt"

if [ "$(cat /etc/install_gazebo 2>/dev/null)" = "no" ]; then
    echo "skip: Gazebo and ros_gz_bridge (not installed in this image)"
else
    [[ "$(gz sim --versions 2>/dev/null)" == 8.* ]] && pass "Gazebo Harmonic (gz sim $(gz sim --versions))" || fail "Gazebo Harmonic" "dev image only; rebuild dev"
    ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1 && pass "ros_gz_bridge" || fail "ros_gz_bridge" "apt install ros-humble-ros-gzharmonic"
fi

for p in custom_msgs plutodrone plutoserver; do
    ros2 pkg prefix $p >/dev/null 2>&1 && pass "$p (pluto_ros2_package)" || fail "$p" "clone pluto_ros2_package into /ws/src, then: cd /ws && colcon build --symlink-install"
done

if [ -n "$DISPLAY" ] && xdpyinfo >/dev/null 2>&1; then pass "X11 display $DISPLAY"
else fail "X11 display" "on the HOST run: xhost +local:docker"; fi

if command -v nvidia-smi >/dev/null && nvidia-smi >/dev/null 2>&1; then
    pass "GPU visible: $(nvidia-smi --query-gpu=name --format=csv,noheader | head -1)"
    glxinfo -B 2>/dev/null | grep -qi nvidia && pass "OpenGL renders on NVIDIA" || warn "OpenGL not on NVIDIA (Gazebo will be slow). Try logging into 'Ubuntu on Xorg'."
else
    warn "no GPU in container (fine for dev-cpu; Gazebo will use software rendering)"
fi

echo
[ $FAILS -eq 0 ] && echo "All checks passed." || { echo "$FAILS check(s) failed."; exit 1; }
