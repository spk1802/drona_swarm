#!/usr/bin/env bash
# Change depth options on the running camera node (inside the container).
#   bash set_depth_options.sh list                 show the depth_module parameters your driver version has
#   bash set_depth_options.sh emitter on|off       IR projector (active vs passive stereo)
#   bash set_depth_options.sh laser <mW>           projector power (D435: up to ~360)
#   bash set_depth_options.sh preset <name|number> visual preset, e.g. "High Accuracy"
# Parameter names vary slightly between driver versions: run `list` first if a set fails.
source /opt/ros/humble/setup.bash
N=/camera/camera
case "$1" in
  list)    ros2 param list $N | grep -i -E "depth_module" ;;
  emitter) [ "$2" = on ] && V=1 || V=0; ros2 param set $N depth_module.emitter_enabled $V ;;
  laser)   ros2 param set $N depth_module.laser_power "$2" ;;
  preset)  ros2 param set $N depth_module.visual_preset "$2"; ros2 param describe $N depth_module.visual_preset ;;
  *) sed -n 2,8p "$0" ;;
esac
