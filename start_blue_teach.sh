#!/usr/bin/env bash
set -euo pipefail

repo=$(cd -- "$(dirname -- "$0")" && pwd)
blue="$HOME/dase_auto/route_trials/blue-y69VnL/DASE7503_Pi_Navigation"
route="$blue/tools/blue_route/route.json"
share="$blue/nav_ws/install/dase_nav/share/dase_nav"
field="$share/config/field_params.yaml"
map="$share/maps/field.yaml"
formal="${JAR_MISSION_CONFIG:-$repo/config/mission_real_20261124.yaml}"
if [[ -n ${JAR_BLUE_FIXED_ROUTE:-} ]]; then
  route="$JAR_BLUE_FIXED_ROUTE"
  map="${JAR_BLUE_MAP:?BlueRoute 固定路线需要对应地图}"
  field=''
fi

alignment_args=()
case "${1:-}" in
  "") ;;
  --align-only|--validate-start) [[ $# -eq 1 ]] || exit 2; alignment_args+=("$1") ;;
  --help|-h) echo 'Usage: bash start_blue_teach.sh [--align-only|--validate-start]'; exit 0 ;;
  *) echo 'Usage: bash start_blue_teach.sh [--align-only|--validate-start]' >&2; exit 2 ;;
esac
for path in "$route" "$map" "$formal" "$repo/scripts/blue_start_align.py"; do
  if [[ ! -f "$path" || ! -r "$path" ]]; then
    echo "[未启动] 无法读取 $path" >&2
    exit 1
  fi
done

scratch=$(mktemp -d "${TMPDIR:-/tmp}/jackandros-blue-teach.XXXXXX")
seed="$scratch/seed.yaml"
cleanup() {
  rm -f -- "$seed"
  rmdir -- "$scratch"
}
trap cleanup EXIT

python3 - "$route" "$field" "$map" "$formal" "$seed" <<'PY'
import json
import math
from pathlib import Path
import sys

import yaml

route_path, map_path, mission_path, seed_path = map(Path, (sys.argv[1], *sys.argv[3:]))
model = json.loads(route_path.read_text(encoding="utf-8"))
if sys.argv[2]:
    field_start = yaml.safe_load(Path(sys.argv[2]).read_text(encoding="utf-8"))["start_pose"]
    assumptions = model["assumptions"]
    start_xy = assumptions["start"]
    read_yaw = assumptions["read_start_end_yaw_rad"]
else:
    field_start = model["start_nominal"]
    start_xy = field_start[:2]
    read_yaw = field_start[2]

def finite_number(value):
    return type(value) in (int, float) and math.isfinite(value)

if (not isinstance(start_xy, list) or len(start_xy) != 2
        or not isinstance(field_start, list) or len(field_start) != 3
        or not all(finite_number(value) for value in (*start_xy, read_yaw, *field_start))):
    raise SystemExit("[未启动] BlueRoute START 数据无效")
if (math.dist(start_xy, field_start[:2]) > 1e-5
        or abs(math.remainder(read_yaw - field_start[2], math.tau)) > 1e-4):
    raise SystemExit("[未启动] BlueRoute START 与场地图参数不一致")

map_data = yaml.safe_load(map_path.read_text(encoding="utf-8"))
image = map_path.parent / map_data["image"]
if not image.is_file():
    raise SystemExit(f"[未启动] 地图图像不存在 {image}")
mission = yaml.safe_load(mission_path.read_text(encoding="utf-8"))
start_pose = [float(start_xy[0]), float(start_xy[1]), math.remainder(read_yaw, math.tau)]
mission["mission_control"]["ros__parameters"]["start_pose"] = start_pose
seed_path.write_text(yaml.safe_dump(mission, sort_keys=False), encoding="utf-8")
print(f"[蓝线路标点] START x={start_pose[0]:.3f} m，y={start_pose[1]:.3f} m，yaw={math.degrees(start_pose[2]):.1f}°")
PY

if [[ ${1:-} == --validate-start ]]; then
  echo '[蓝线路起点] 检查停稳时的实际位姿。'
else
  echo '[蓝线路起点] 将低速微调已在 START 附近且朝西的空载小车。'
fi
JAR_BLUE_TEACH=1 JAR_ALIGN_START=1 JAR_BLUE_ROUTE="$route" JAR_TEACH_MAP="$map" JAR_MISSION_CONFIG="$seed" \
  bash "$repo/start_teach.sh" --at-start "${alignment_args[@]}"
