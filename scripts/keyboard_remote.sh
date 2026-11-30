#!/usr/bin/env bash
# Run from a graphical desktop on the robot or the simulation computer.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
workspace="${JAR_WORKSPACE:-$repo/ros2_ws}"
if [[ ! -f "$workspace/install/setup.bash" ]]; then
  echo "Workspace not built: $workspace (set JAR_WORKSPACE to your ros2_ws)" >&2
  exit 1
fi
source "$workspace/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if [[ -z "${DISPLAY:-}" ]]; then
  echo 'Open a terminal in the graphical desktop or remote desktop first.' >&2
  exit 1
fi
echo 'Hold W/S/A/D/Q/E. Space stops/cancels; R raises, F lowers; O starts autonomous transport.'
echo 'Obstacle checks are controlled separately by motion_supervisor; this script does not disable them.'
exec ros2 run jar_bringup remote_control "$@"
