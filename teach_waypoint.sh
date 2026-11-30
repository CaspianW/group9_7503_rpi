#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
for setup in \
  "${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash" \
  "${JAR_CAMERA_WORKSPACE:-$HOME/camera_ws}/install/setup.bash" \
  "$HOME/jar_camera_ws/install/setup.bash"; do
  if [[ -f "$setup" ]]; then source "$setup"; fi
done
source "$repo/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-89}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
exec python3 "$repo/scripts/teach_waypoint.py" "$@"
