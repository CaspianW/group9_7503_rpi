#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")" && pwd)
if [[ ${1:-} == --help ]]; then
  echo 'Usage: bash check_blue_start.sh'
  echo 'Measure START pose from nearby walls with the robot stopped.'
  exit 0
fi
[[ $# -eq 0 ]] || exit 2
route="$repo/config/blue_route/fixed_route.json"
if [[ ! -r "$route" ]]; then
  route="$HOME/dase_auto/route_trials/blue-y69VnL/DASE7503_Pi_Navigation/tools/blue_route/route.json"
fi
pi_config="${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}"
[[ -r "$route" ]] || { echo '无法读取 BlueRoute 路线'; exit 1; }
source /opt/ros/jazzy/setup.bash
source "${JAR_DRIVERS_WORKSPACE:-$HOME/jar_drivers_ws}/install/setup.bash"
source "$repo/ros2_ws/install/setup.bash"
settings=$(python3 - "$pi_config" <<'PY'
from pathlib import Path
import sys
import yaml

p=Path(sys.argv[1]).expanduser().resolve()
data=yaml.safe_load(p.read_text(encoding="utf-8"))
def resolve(value):
    val=Path(value).expanduser()
    return val if val.is_absolute() else p.parent/val
config=yaml.safe_load(resolve(data["mapping"]).read_text(encoding="utf-8"))
print(resolve(data["lidar_dev"]))
print(resolve(data.get("runs",str(Path.home()/"jar_runs"))))
for key in ("laser_x","laser_y","laser_yaw"):
    print(float(config[key]))
PY
)
mapfile -t values <<< "$settings"
[[ ${#values[@]} -eq 5 ]] || exit 1
lidar=${values[0]}
runs=${values[1]}
[[ -c "$lidar" ]] || { echo '[起点核验] 未找到 MS200 雷达串口'; exit 1; }
mkdir -p -- "$runs"
log_dir=$(mktemp -d "$runs/blue-start-check-XXXXXX")
lidar_pid=''
cleanup() {
  if [[ -n "$lidar_pid" ]]; then kill -TERM -- "-$lidar_pid" 2>/dev/null || true; fi
}
trap cleanup EXIT
if pgrep -f '(^|/)mission_node( |$)' >/dev/null; then
  echo '请先结束当前搬运任务，再停稳检查起点。'
  exit 1
fi
owner=$(fuser "$lidar" 2>/dev/null | tr -d '[:space:]' || true)
if [[ -n "$owner" ]]; then
  [[ "$owner" =~ ^[0-9]+$ && "$(ps -p "$owner" -o args=)" == *'/oradar_scan '* ]] || {
    echo '雷达串口正在被其他程序使用。'
    exit 1
  }
  while IFS='=' read -r key value; do
    case "$key" in ROS_DOMAIN_ID|ROS_AUTOMATIC_DISCOVERY_RANGE) export "$key=$value" ;; esac
  done < <(tr '\0' '\n' < /proc/"$owner"/environ)
else
  exec 9>"$runs/session.lock"
  flock -n 9 || { echo '已有机器人会话，请停车后重试。'; exit 1; }
  if fuser -s "$lidar"; then echo '雷达刚被另一程序占用。'; exit 1; fi
  export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  setsid ros2 run oradar_lidar oradar_scan --ros-args \
    -r __node:=blue_start_check_ms200 -p device_model:=MS200 -p frame_id:=laser \
    -p scan_topic:=/scan -p "port_name:=$lidar" -p baudrate:=230400 \
    -p angle_min:=0.0 -p angle_max:=360.0 -p range_min:=0.05 -p range_max:=12.0 \
    -p clockwise:=false -p motor_speed:=10 >"$log_dir/lidar.log" 2>&1 9>&- &
  lidar_pid=$!
fi
printf '记录目录 %s\n' "$log_dir"
timeout 12s python3 "$repo/scripts/blue_start_check.py" capture "$log_dir/scan.npz" \
  "${values[2]}" "${values[3]}" "${values[4]}"
timeout 25s python3 "$repo/scripts/blue_start_check.py" check "$log_dir/scan.npz" "$route"
