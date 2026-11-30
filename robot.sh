#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")" && pwd)
# Every public transport entry uses the surveyed ABCD session.
if [[ ${1:-} == mission ]]; then
  shift
  exec bash "$repo/start_mission.sh" "$@"
fi
source /opt/ros/jazzy/setup.bash
source "${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash"
camera_setup="${JAR_CAMERA_WORKSPACE:-$HOME/camera_ws}/install/setup.bash"
if [[ -f "$camera_setup" ]]; then source "$camera_setup"; fi
if [[ -z "${JAR_CAMERA_WORKSPACE:-}" && -f "$HOME/jar_camera_ws/install/setup.bash" ]]; then
  source "$HOME/jar_camera_ws/install/setup.bash"
fi
source "$repo/ros2_ws/install/setup.bash"
source "$repo/scripts/camera_runtime.sh"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
exec python3 -u "$repo/scripts/robot_session.py" --config "${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}" "$@"
