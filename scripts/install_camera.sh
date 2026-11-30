#!/usr/bin/env bash
# Isolated Raspberry Pi libcamera fork; never overwrites an existing checkout.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
workspace=${1:-"$HOME/jar_camera_ws"}
sudo apt-get update
sudo apt-get install -y git build-essential cmake meson ninja-build pkg-config \
  python3-colcon-meson python3-rosdep python3-ply python3-jinja2 python3-yaml \
  libyaml-dev libgnutls28-dev libudev-dev libevent-dev libdrm-dev libjpeg-dev libtiff-dev
mkdir -p "$workspace/src"
checkout() {
  local name=$1 url=$2 ref=$3
  if [[ ! -d "$workspace/src/$name" ]]; then
    git clone "$url" "$workspace/src/$name"
    git -C "$workspace/src/$name" checkout --detach "$ref"
  fi
  [[ "$(git -C "$workspace/src/$name" rev-parse HEAD)" == "$ref" ]] || {
    echo "Different existing $name version; use a new camera workspace instead of overwriting it." >&2; exit 1;
  }
}
checkout libcamera https://github.com/raspberrypi/libcamera.git 670581c2f85fed5b4596bc19275748a7b8316579
checkout camera_ros https://github.com/christianrauch/camera_ros.git 9e94b5b6d6cacbe77dc893d54735f06b4a2fd16f
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then sudo rosdep init; fi
rosdep update --rosdistro jazzy
cd "$workspace"
rosdep install -y --from-paths src --ignore-src --rosdistro jazzy --skip-keys=libcamera
export CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --executor sequential --event-handlers console_direct+
source install/setup.bash
ros2 pkg executables camera_ros
echo 'Camera driver built; CSI enumeration, image and intrinsic calibration still need the real camera.'
