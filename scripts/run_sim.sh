#!/usr/bin/env bash
set -eo pipefail
mode=${1:-native}
[[ "$mode" != native ]] || mode=full
[[ "$mode" == full || "$mode" == front120 ]] || { echo 'Mode must be full or front120'; exit 2; }
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
source /opt/ros/jazzy/setup.bash
source "$repo/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-73}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=${LP_NUM_THREADS:-4}
export OMP_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export QT_QPA_PLATFORM=offscreen
exec ros2 launch jar_gazebo sim_mission.launch.py gui:=false rviz:=false eval:=true lidar_mode:="$mode" "${@:2}"
