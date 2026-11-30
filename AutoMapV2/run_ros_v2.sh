#!/usr/bin/env bash
# Local source artifact. This script is not uploaded or run on the Pi by this task.
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd)
mode=${1:---observe}
if [[ $# -gt 1 || ( "$mode" != --observe && "$mode" != --execute ) ]]; then
  echo 'Usage: bash run_ros_v2.sh [--observe|--execute]' >&2
  exit 2
fi
source /opt/ros/jazzy/setup.bash
stage=${JAR_V2_TEST_STAGE:-full}
case "$stage" in prepare|start|rack_a|full) ;; *) echo '[未启动] JAR_V2_TEST_STAGE必须为prepare、start、rack_a或full' >&2; exit 2 ;; esac
platform=${JAR_V2_PLATFORM:-$HOME/JackandRos}
for workspace in "$HOME/jar_drivers_ws" "$HOME/camera_ws" "$HOME/jar_camera_ws" "$platform/ros2_ws"; do
  if [[ -f "$workspace/install/setup.bash" ]]; then source "$workspace/install/setup.bash"; fi
done
# Keep the existing camera installation untouched; scope its runtime library
# path to this V2 session, matching the on-device camera stack.
camera_stack_lib="$HOME/camera_stack/install/lib"
if [[ -r "$camera_stack_lib/libcamera.so.0.8" && ":${LD_LIBRARY_PATH:-}:" != *":$camera_stack_lib:"* ]]; then
  export LD_LIBRARY_PATH="$camera_stack_lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
unset camera_stack_lib
export PYTHONPATH="$root${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID=${JAR_BLUE_ROS_DOMAIN_ID:-87}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
echo "[升降约定] 抬升=${JAR_V2_LIFT_UP:-160}°  下降=${JAR_V2_LIFT_DOWN:-20}°（与车上遥控 r=160 升、f=20 降一致；实测相反时设置 JAR_V2_LIFT_UP/JAR_V2_LIFT_DOWN）"
if [[ $mode == --observe ]]; then
  echo '[只读观察] 不启动驱动、不发送速度或升降、不改变运动控制归属。'
  exec python3 -m auto_v2.ros --config "$root/config"
fi
# Share the original robot session lock. Never kill or reuse somebody else's nodes.
runs=${JAR_RUNS:-$HOME/jar_runs}
mkdir -p -- "$runs"
exec 9>"$runs/session.lock"
flock -n 9 || { echo '[未启动] 已有机器人会话；请先正常结束旧会话。' >&2; exit 1; }
if pgrep -f '[/]mission_node|[/]v8_serial_bridge|[/]oradar_scan|[p]repare_online.sh' >/dev/null; then
  echo '[未启动] 检测到旧任务或驱动进程；请先正常结束旧会话。' >&2
  exit 1
fi
trace=$(mktemp -d "$runs/auto_v2_XXXXXX")
driver=''
recorder=''
cleanup() {
  trap '' INT TERM
  # Reap only the process groups started by this script.
  for owned in "$recorder" "$driver"; do
    if [[ -n "$owned" ]]; then kill -INT -- "-$owned" 2>/dev/null || true; fi
  done
  for attempt in 1 2 3 4 5; do
    sleep 1
    alive=false
    for owned in "$recorder" "$driver"; do
      if [[ -n "$owned" ]] && kill -0 "$owned" 2>/dev/null; then alive=true; fi
    done
    if [[ $alive == false ]]; then break; fi
  done
  for owned in "$recorder" "$driver"; do
    if [[ -n "$owned" ]]; then
      kill -TERM -- "-$owned" 2>/dev/null || true
      sleep .2
      kill -KILL -- "-$owned" 2>/dev/null || true
      wait "$owned" 2>/dev/null || true
    fi
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
echo "[V2准备] 日志：$trace；等待V2_OUTSIDE_READY后，另一终端执行 enter_v2.sh。"
cp -R -- "$root/config" "$trace/config"
setsid ros2 launch "$root/launch/platform.launch.py" >"$trace/platform.log" 2>&1 &
driver=$!
setsid ros2 bag record -o "$trace/bag" /odom /scan /scan_filtered \
  /qr_observation /v8_status /lifter_state /cmd_vel_dock /cmd_vel /mission_state /tf /tf_static \
  /amcl_pose /known_obstacle_map /emergency_stop /teleop_active >"$trace/recorder.log" 2>&1 &
recorder=$!
python3 -m auto_v2.ros --execute --test-stage "$stage" --config "$root/config" --output "$trace" \
  --watch-pid "$driver" --watch-pid "$recorder" 2>&1 | tee "$trace/mission.log"
