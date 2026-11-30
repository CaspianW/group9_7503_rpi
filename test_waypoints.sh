#!/usr/bin/env bash
set -euo pipefail

repo=$(cd -- "$(dirname -- "$0")" && pwd)
formal="${JAR_MISSION_CONFIG:-$repo/config/mission_real_20261124.yaml}"
pi_config="${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}"

usage() {
  cat <<'USAGE'
Usage: bash test_waypoints.sh new <case>
       bash test_waypoints.sh mark <case> <target>
       bash test_waypoints.sh diff <case>
       bash test_waypoints.sh run <case>
USAGE
}

action=${1:-}
case "$action" in
  --help|-h) usage; exit 0 ;;
  new|diff|run) [[ $# -eq 2 ]] || { usage >&2; exit 2; } ;;
  mark) [[ $# -eq 3 ]] || { usage >&2; exit 2; } ;;
  *) usage >&2; exit 2 ;;
esac

case_name=$2
if [[ ! "$case_name" =~ ^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$ ]]; then
  echo '测试名须以字母或数字开头，最多 64 个字符，仅用字母、数字、下划线和连字符。' >&2
  exit 2
fi

cases="$HOME/jar_runs/waypoint_tests"
case_dir="$cases/$case_name"
baseline="$case_dir/baseline.yaml"
draft="$case_dir/mission.yaml"

if [[ "$action" == new ]]; then
  mkdir -p -- "$cases"
  if ! mkdir -- "$case_dir"; then
    echo "无法建立新测试目录 $case_dir" >&2
    exit 1
  fi
  if ! cp -- "$formal" "$baseline" ||
     ! python3 "$repo/scripts/test_waypoint_profile.py" "$baseline" "$draft"; then
    rm -f -- "$baseline" "$draft"
    rmdir -- "$case_dir" || true
    exit 1
  fi
  printf '%s\n' "测试配置 $draft"
  exit 0
fi

if [[ ! -d "$case_dir" || -L "$case_dir" || ! -f "$draft" || -L "$draft" ]]; then
  echo "测试配置不存在或路径无效 $draft" >&2
  exit 1
fi

if [[ "$action" == diff ]]; then
  if diff -u -- "$baseline" "$draft"; then
    exit 0
  else
    status=$?
    if [[ $status -eq 1 ]]; then exit 0; fi
    exit "$status"
  fi
fi

runs=$(python3 - "$pi_config" <<'PY'
import pathlib
import sys
import yaml

config = pathlib.Path(sys.argv[1]).expanduser().resolve()
data = yaml.safe_load(config.read_text(encoding="utf-8"))
path = pathlib.Path(data.get("runs", pathlib.Path.home() / "jar_runs")).expanduser()
print((path if path.is_absolute() else config.parent / path).resolve())
PY
)

teach_is_ready() {
  local ready_file="$runs/teach.ready"
  teach_ready=()
  if [[ ! -r "$ready_file" ]] || ! mapfile -t teach_ready < "$ready_file"; then
    return 1
  fi
  [[ ${#teach_ready[@]} -eq 6 &&
     ${teach_ready[0]} =~ ^[1-9][0-9]*$ &&
     ${teach_ready[1]} =~ ^[1-9][0-9]*$ &&
     ${teach_ready[2]} =~ ^[1-9][0-9]*$ ]] &&
     kill -0 "${teach_ready[0]}" "${teach_ready[1]}" "${teach_ready[2]}" 2>/dev/null
}

if [[ "$action" == mark ]]; then
  exec 9>"$case_dir/draft.lock"
  if ! flock -n 9; then
    echo '此测试配置正在采集点位。' >&2
    exit 1
  fi
  if ! teach_is_ready; then
    echo '标点会话未就绪，请先启动标点会话并等待 TEACH_READY。' >&2
    exit 1
  fi
  export ROS_DOMAIN_ID="${teach_ready[3]}"
  export ROS_AUTOMATIC_DISCOVERY_RANGE="${teach_ready[4]}"
  exec bash "$repo/teach_waypoint.sh" --target "$3" --config "$draft" \
    --output-dir "$case_dir/samples" \
    --check-map "$repo/ros2_ws/src/jar_navigation/maps/course_prior.yaml" --write
fi

if teach_is_ready; then
  echo '标点会话仍在运行，请先退出标点会话。' >&2
  exit 1
fi
exec bash "$repo/start_mission.sh" "mission_params:=$draft"
