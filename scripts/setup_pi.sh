#!/usr/bin/env bash
set -euo pipefail
source /etc/os-release
[[ "$VERSION_ID" == 24.04 ]] || { echo 'Ubuntu 24.04 arm64 is required for this Jazzy deployment'; exit 1; }
[[ "$(uname -m)" == aarch64 ]] || { echo 'Run on the Raspberry Pi 5 arm64 OS'; exit 1; }
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'Install ROS 2 Jazzy ros-base using docs.ros.org first'; exit 1; }
sudo apt-get update
sudo apt-get install -y build-essential cmake git psmisc util-linux python3-tk ros-jazzy-camera-calibration ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-mppi-controller ros-jazzy-slam-toolbox ros-jazzy-cv-bridge python3-colcon-common-extensions python3-opencv python3-pyzbar python3-yaml python3-qrcode python3-pytest python3-serial ros-jazzy-teleop-twist-keyboard
set +u
source /opt/ros/jazzy/setup.bash
set -u
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
cd "$repo/ros2_ws"
colcon build --symlink-install --packages-ignore jar_gazebo
echo 'Install the MS200 oradar_lidar and camera_ros/libcamera drivers next (see docs/DEPLOYMENT.md).'
echo 'Use persistent /dev/serial/by-id device names. The micro_ros_agent is needed only for base_transport:=microros.'
