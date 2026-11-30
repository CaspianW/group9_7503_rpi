#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
for setup in "${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash" "${JAR_CAMERA_WORKSPACE:-$HOME/camera_ws}/install/setup.bash" "$HOME/jar_camera_ws/install/setup.bash"; do
  if [[ -f "$setup" ]]; then source "$setup"; fi
done
if [[ -f "$repo/ros2_ws/install/setup.bash" ]]; then source "$repo/ros2_ws/install/setup.bash"; fi
source "$repo/scripts/camera_runtime.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
mkdir -p "$repo/run"
exec flock -n "$repo/run/terminal_remote.lock" python3 -u "$repo/scripts/terminal_remote.py" "$@"
