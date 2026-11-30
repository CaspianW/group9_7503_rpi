#!/usr/bin/env bash
set -euo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
test -f /opt/ros/jazzy/setup.bash || { echo 'ROS 2 Jazzy is required'; exit 1; }
test -f "$repo/ros2_ws/install/local_setup.bash" || { echo 'Build ros2_ws with colcon first'; exit 1; }
set +u
source /opt/ros/jazzy/setup.bash
source "$repo/ros2_ws/install/local_setup.bash"
set -u
exec python3 "$repo/scripts/auto_map.py" "$@"
