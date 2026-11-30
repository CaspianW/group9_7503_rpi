#!/usr/bin/env bash
# Deploy on Ubuntu 24.04 arm64; does not flash firmware or move the robot.
set -euo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
if [[ $# -ne 2 ]]; then
  echo "Usage: bash scripts/deploy_pi.sh ESP32_DEVICE MS200_DEVICE" >&2
  exit 2
fi
base=$1
lidar=$2
for device in "$base" "$lidar"; do
  [[ -c "$device" ]] || { echo "Missing serial device: $device" >&2; exit 1; }
  [[ -r "$device" && -w "$device" ]] || {
    echo "Serial permission missing: $device. Add user to dialout, log out/in, then retry." >&2; exit 1;
  }
done
[[ "$(readlink -f -- "$base")" != "$(readlink -f -- "$lidar")" ]] || {
  echo 'ESP32 and MS200 must use different devices' >&2; exit 1;
}
command -v fuser >/dev/null || { echo 'Install psmisc for serial ownership checks' >&2; exit 1; }
for device in "$base" "$lidar"; do
  if sudo fuser "$device"; then
    echo "Serial device is in use: $device; stop its owner before deployment" >&2; exit 1
  fi
done
bash "$repo/scripts/setup_pi.sh"
bash "$repo/scripts/install_ms200.sh"
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/jar_drivers_ws/install/setup.bash"
source "$repo/ros2_ws/install/setup.bash"
set -u
ros2 pkg prefix oradar_lidar
ros2 pkg prefix jar_bringup
ros2 pkg prefix jar_navigation
python3 "$repo/scripts/configure_pi.py" "$base" "$lidar"
set +u
camera_setup="${JAR_CAMERA_WORKSPACE:-$HOME/camera_ws}/install/setup.bash"
if [[ -f "$camera_setup" ]]; then source "$camera_setup"; fi
if ! ros2 pkg prefix camera_ros; then
  bash "$repo/scripts/install_camera.sh" "$HOME/jar_camera_ws"
  source "$HOME/jar_camera_ws/install/setup.bash"
fi
set -u
echo 'Build/device checks passed; live calibration, sensors, TF and obstacle clearance remain unverified.'
echo 'Review ~/.config/jackandros/pi.yaml and site files, then: bash robot.sh check'
echo 'Odometry: bash robot.sh calibrate; mapping: bash start_mapping.sh'
echo 'Transport: bash start_mission.sh (or bash robot.sh mission); remote O: bash open_remote.sh'
echo 'Optional prewarm: bash prepare_online.sh; after PREPARED: bash begin_online.sh or remote O'
