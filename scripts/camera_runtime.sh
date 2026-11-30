#!/usr/bin/env bash
# The standalone Raspberry Pi camera stack is outside the ROS overlay.
camera_stack_lib="$HOME/camera_stack/install/lib"
if [[ -r "$camera_stack_lib/libcamera.so.0.8" && ":${LD_LIBRARY_PATH:-}:" != *":$camera_stack_lib:"* ]]; then
  export LD_LIBRARY_PATH="$camera_stack_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
unset camera_stack_lib
