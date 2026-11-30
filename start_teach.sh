#!/usr/bin/env bash
set -eo pipefail

repo=$(cd -- "$(dirname -- "$0")" && pwd)
config="${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}"
mission_config="${JAR_MISSION_CONFIG:-$repo/config/mission_real_20261124.yaml}"
align_start="${JAR_ALIGN_START:-0}"
at_start=false
mode=interactive
validate_start=false
usage() {
  echo 'Usage: bash start_teach.sh [--at-start] [--localization-only|--align-only|--validate-start] | --teleop'
}
for arg in "$@"; do
  case "$arg" in
    --at-start) at_start=true ;;
    --localization-only) [[ $mode == interactive ]] || { usage >&2; exit 2; }; mode=localization ;;
    --align-only) [[ $mode == interactive ]] || { usage >&2; exit 2; }; mode=alignment ;;
    --validate-start) [[ $mode == interactive ]] || { usage >&2; exit 2; }; mode=alignment; validate_start=true ;;
    --teleop) [[ $mode == interactive ]] || { usage >&2; exit 2; }; mode=teleop ;;
    --help|-h) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
  esac
done
if [[ $mode == teleop && $at_start == true ]]; then usage >&2; exit 2; fi
if [[ $mode == alignment && $align_start != 1 ]]; then usage >&2; exit 2; fi
if [[ $align_start == 1 && $at_start != true ]]; then
  echo '[未启动] START 自动微调需要 --at-start。' >&2
  exit 2
fi

source /opt/ros/jazzy/setup.bash
drivers_setup="${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash"
if [[ -f "$drivers_setup" ]]; then source "$drivers_setup"; fi
source "$repo/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-89}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

readarray -t settings < <(python3 - "$config" <<'PY'
import pathlib, sys, yaml
config = pathlib.Path(sys.argv[1]).expanduser().resolve()
c = yaml.safe_load(config.read_text(encoding="utf-8"))
def path(value):
    value = pathlib.Path(value).expanduser()
    return value if value.is_absolute() else config.parent / value
mapping = path(c["mapping"])
m = yaml.safe_load(mapping.read_text(encoding="utf-8"))
for value in (
    path(c["serial_dev"]),
    path(c["lidar_dev"]),
    m["laser_x"],
    m["laser_y"],
    m["laser_z"],
    m["laser_yaw"],
    path(c.get("runs", pathlib.Path.home() / "jar_runs")),
    path(c["odom_params"]) if c.get("odom_params") else "",
):
    print(value)
PY
)
[[ ${#settings[@]} -eq 8 ]] || { echo '[未启动] 无法读取 pi.yaml 或雷达安装配置' >&2; exit 1; }

serial_dev=${settings[0]}
lidar_dev=${settings[1]}
laser_x=${settings[2]}
laser_y=${settings[3]}
laser_z=${settings[4]}
laser_yaw=${settings[5]}
runs=${settings[6]}
odom_params=${settings[7]}
ready_file="$runs/teach.ready"

if [[ $mode == teleop ]]; then
  ready=()
  if [[ -r "$ready_file" ]]; then mapfile -t ready < "$ready_file" || true; fi
  if [[ ${#ready[@]} -ne 6 || ${ready[3]} != "$ROS_DOMAIN_ID" ||
        ${ready[4]} != "$ROS_AUTOMATIC_DISCOVERY_RANGE" ||
        ! ${ready[0]} =~ ^[1-9][0-9]*$ || ! ${ready[1]} =~ ^[1-9][0-9]*$ ||
        ! ${ready[2]} =~ ^[1-9][0-9]*$ ]] ||
      ! kill -0 "${ready[0]}" "${ready[1]}" "${ready[2]}" 2>/dev/null; then
    echo '[未启动] 未找到已就绪的标点会话' >&2
    exit 1
  fi
  exec env JAR_TEACH_ONLY=1 bash "$repo/open_terminal_remote.sh"
fi

mkdir -p "$runs"
exec 9>"$runs/session.lock"
flock -n 9 || { echo '[未启动] 已有机器人任务或标点会话' >&2; exit 1; }
[[ -c "$serial_dev" && -c "$lidar_dev" ]] || {
  echo '[未启动] ESP32 或 MS200 设备不存在' >&2
  exit 1
}
[[ "$(readlink -f "$serial_dev")" != "$(readlink -f "$lidar_dev")" ]] || {
  echo '[未启动] ESP32 和 MS200 指向同一设备' >&2
  exit 1
}
if command -v fuser >/dev/null && fuser -s "$serial_dev" "$lidar_dev"; then
  echo '[未启动] 已有进程占用 ESP32 或 MS200 串口' >&2
  exit 1
fi

if pgrep -f '(^|/)mission_node( |$)' >/dev/null; then
  echo '[未启动] mission_node 正在运行；先停止自动任务' >&2
  exit 1
fi
nodes=$(timeout 15s ros2 node list --no-daemon || true)
if grep -Eq '(^|/)(v8_serial_bridge|motion_supervisor|controller_server|planner_server|amcl|map_server)$' <<<"$nodes"; then
  echo '[未启动] 已有底盘、定位或导航节点；先结束后再启动标点会话' >&2
  exit 1
fi

stamp=$(date +%Y%m%d_%H%M%S_%N)
log_dir="$runs/teach_$stamp"
mkdir -p "$log_dir"
bringup=''
navigation=''
ready_tmp="$runs/.teach.ready.$$"
cleanup() {
  trap '' INT TERM
  rm -f -- "$ready_file" "$ready_tmp"
  for pid in "$navigation" "$bringup"; do
    [[ -z "$pid" ]] || kill -TERM -- "-$pid" 2>/dev/null || true
  done
  sleep 1
  for pid in "$navigation" "$bringup"; do
    [[ -z "$pid" ]] || kill -KILL -- "-$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT
trap 'exit 130' INT TERM

map_file="${JAR_TEACH_MAP:-}"
if [[ -z "$map_file" ]]; then
  map_file="$(ros2 pkg prefix jar_navigation)/share/jar_navigation/maps/course_prior.yaml"
fi
if [[ ! -f "$map_file" || ! -r "$map_file" ]]; then
  echo "[未启动] 无法读取标点地图 $map_file" >&2
  exit 1
fi
odom_arg=()
if [[ -n "$odom_params" ]]; then
  [[ -r "$odom_params" ]] || { echo "[未启动] 无法读取里程计参数 $odom_params" >&2; exit 1; }
  odom_arg=("odom_params_file:=$odom_params")
fi
blue_map_arg=()
if [[ -n ${JAR_BLUE_FIXED_ROUTE:-} ]]; then blue_map_arg+=(known_obstacles_only:=true); fi
if [[ -n ${JAR_CHASSIS_BOUNDS_JSON:-} ]]; then
  blue_map_arg+=("chassis_bounds_json:=$JAR_CHASSIS_BOUNDS_JSON")
fi
setsid ros2 launch jar_bringup bringup.launch.py \
  base_transport:=v8 "serial_dev:=$serial_dev" "lidar_dev:=$lidar_dev" \
  camera:=false qr_scanner:=false lidar_mode:=full allow_lateral_motion:=true \
  self_filter_mode:=geometry self_filter_required:=false "${blue_map_arg[@]}" \
  "laser_x:=$laser_x" "laser_y:=$laser_y" "laser_z:=$laser_z" "laser_yaw:=$laser_yaw" "${odom_arg[@]}" \
  >"$log_dir/bringup.log" 2>&1 9>&- &
bringup=$!

wait_topic() {
  local topic=$1 type=$2 deadline=$((SECONDS + 25))
  while (( SECONDS < deadline )) && kill -0 "$bringup" 2>/dev/null; do
    if timeout 5s ros2 topic echo --once --qos-reliability best_effort "$topic" "$type" >"$log_dir/${topic#/}_once.log" 2>&1; then
      return 0
    fi
  done
  echo "[未启动] 未收到 $topic；查看 $log_dir/bringup.log" >&2
  return 1
}

wait_topic /odom nav_msgs/msg/Odometry
wait_topic /scan sensor_msgs/msg/LaserScan

if [[ $mode == alignment ]] && ros2 pkg prefix nav2_bringup >/dev/null 2>&1; then
  nav_share="$(ros2 pkg prefix jar_navigation)/share/jar_navigation"
  localization_params="$log_dir/localization_params.yaml"
  python3 - "$nav_share/config/nav2_omni.yaml" "$map_file" "$localization_params" <<'PYMAP'
import sys
from pathlib import Path
import yaml

original, map_file, output = map(Path, sys.argv[1:])
params = yaml.safe_load(original.read_text(encoding="utf-8"))
params.setdefault("map_server", {}).setdefault("ros__parameters", {})["yaml_filename"] = str(map_file.resolve(strict=True))
output.write_text(yaml.safe_dump(params, sort_keys=False), encoding="utf-8")
PYMAP
  setsid ros2 launch nav2_bringup localization_launch.py \
    "params_file:=$localization_params" \
    use_sim_time:=false use_composition:=False autostart:=true \
    >"$log_dir/navigation.log" 2>&1 9>&- &
else
  setsid ros2 launch jar_navigation navigation.launch.py \
    "map:=$map_file" controller_mode:=omni lidar_mode:=full \
    use_sim_time:=false rviz:=false \
    >"$log_dir/navigation.log" 2>&1 9>&- &
fi
navigation=$!

wait_active() {
  local node=$1 state deadline=$((SECONDS + 30))
  while (( SECONDS < deadline )) && kill -0 "$navigation" "$bringup" 2>/dev/null; do
    state=$(timeout 4s ros2 lifecycle get "$node" 2>/dev/null || true)
    [[ "$state" == active* ]] && return 0
    sleep 1
  done
  echo "[未启动] $node 未进入 active；查看 $log_dir/navigation.log" >&2
  return 1
}

wait_active /map_server
wait_active /amcl
localize_args=("$mission_config")
if [[ $at_start == false ]]; then localize_args+=(--verify-only); fi
if [[ $align_start == 1 ]]; then
  snapshot="$log_dir/start_scan.npz"
  seed_yaml="$log_dir/measured_start.yaml"
  if ! timeout 12s python3 "$repo/scripts/blue_start_check.py" capture "$snapshot" \
      "$laser_x" "$laser_y" "$laser_yaw" >"$log_dir/start_seed.log" 2>&1; then
    echo "[未启动] 未获得新鲜 START 雷达数据；查看 $log_dir/start_seed.log" >&2
    exit 1
  fi
  seed_status=0
  timeout 25s python3 "$repo/scripts/blue_start_check.py" check "$snapshot" \
    "$JAR_BLUE_ROUTE" >>"$log_dir/start_seed.log" 2>&1 || seed_status=$?
  if [[ $seed_status != 0 && $seed_status != 2 ]]; then
    echo "[未启动] 未获得可靠 START 墙面定位；查看 $log_dir/start_seed.log" >&2
    exit 1
  fi
  python3 - "$log_dir/start_scan.json" "$mission_config" "$seed_yaml" <<'PYSEED'
import json
from pathlib import Path
import sys
import yaml

report, formal, output = map(Path, sys.argv[1:])
fit = json.loads(report.read_text(encoding="utf-8"))
if fit["near_start"] is not True:
    raise SystemExit("[未启动] 请将小车移近 START 并朝西后重试")
config = yaml.safe_load(formal.read_text(encoding="utf-8"))
config["mission_control"]["ros__parameters"]["start_pose"] = fit["measured"]
output.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
PYSEED
  localize_args=("$seed_yaml" --wall-seed)
fi
if ! timeout 35s python3 "$repo/scripts/teach_localize.py" "${localize_args[@]}" >"$log_dir/localization.log" 2>&1; then
  echo "[未启动] 未验证 map → base_link；查看 $log_dir/localization.log" >&2
  exit 1
fi
if [[ $mode != alignment ]]; then wait_active /controller_server; fi

if [[ $align_start == 1 ]]; then
  align_args=()
  if [[ -n ${JAR_BLUE_FIXED_ROUTE:-} ]]; then align_args+=(--fixed-route "$JAR_BLUE_FIXED_ROUTE"); fi
  if [[ $validate_start == true ]]; then align_args+=(--validate-only); fi
  echo '[起点] 核验 START 定位。'
  if ! timeout 55s python3 "$repo/scripts/blue_start_align.py" "$mission_config" "$map_file" "${align_args[@]}" \
      >"$log_dir/start_align.log" 2>&1 9>&-; then
    echo "[未启动] START 微调未完成；查看 $log_dir/start_align.log" >&2
    exit 1
  fi
  cat "$log_dir/start_align.log"
  if [[ $mode == alignment ]]; then exit 0; fi
fi

printf '%s\n' "$$" "$bringup" "$navigation" "$ROS_DOMAIN_ID" "$ROS_AUTOMATIC_DISCOVERY_RANGE" "$log_dir" >"$ready_tmp"
mv -f -- "$ready_tmp" "$ready_file"

echo "TEACH_READY $log_dir"
echo "[标定会话] 日志：$log_dir"
if [[ $mode == localization ]]; then
  wait -n "$bringup" "$navigation"
  exit
fi
echo '[遥控] W/S 前后，A/D 横移，Q/E 转向，空格停车，Ctrl+C 结束标定会话。'
echo '[标点] 在另一终端停止小车后运行 teach_waypoint.sh。'
JAR_TEACH_ONLY=1 bash "$repo/open_terminal_remote.sh" 9>&-
