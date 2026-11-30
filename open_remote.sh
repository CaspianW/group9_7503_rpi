#!/usr/bin/env bash
set -eo pipefail
base=$(cd -- "$(dirname -- "$0")" && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
export JAR_WORKSPACE="$base/ros2_ws"
mkdir -p "$base/run"
exec flock -n "$base/run/remote.lock" bash "$base/scripts/keyboard_remote.sh" --ros-args -p down_angle:=160 -p up_angle:=20 -p mission_entry:="$base/start_mission.sh"
