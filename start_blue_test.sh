#!/usr/bin/env bash
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")" && pwd)

case "${1:-}" in
  ''|--check|--check-start) [[ $# -le 1 ]] || exit 2 ;;
  -h|--help) echo 'Usage: bash start_blue_test.sh [--check|--check-start]'; exit 0 ;;
  *) echo 'Usage: bash start_blue_test.sh [--check|--check-start]' >&2; exit 2 ;;
esac

bundle="$repo/config/blue_route"
route="$bundle/fixed_route.json"
map="$bundle/field.yaml"
formal="${JAR_MISSION_CONFIG:-$repo/config/mission_real_20261124.yaml}"
devices="${JAR_PI_CONFIG:-$HOME/.config/jackandros/pi.yaml}"
scratch=$(mktemp -d "${TMPDIR:-/tmp}/jackandros-blue-test.XXXXXX")
mission="$scratch/mission.yaml"
trap 'rm -f -- "$mission"; rmdir -- "$scratch"' EXIT

source /opt/ros/jazzy/setup.bash
source "$repo/ros2_ws/install/setup.bash"
python3 "$repo/scripts/blue_test_config.py" "$route" "$map" "$formal" "$devices" "$mission"
if [[ ${1:-} == --check ]]; then exit 0; fi

export ROS_DOMAIN_ID="${JAR_BLUE_ROS_DOMAIN_ID:-87}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
JAR_CHASSIS_BOUNDS_JSON=$(python3 - "$route" <<'PY'
import json
from pathlib import Path
import sys

route = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
print(json.dumps(route["assumptions"]["chassis_bounds_base_link_m"], separators=(",", ":")))
PY
)
export JAR_CHASSIS_BOUNDS_JSON
alignment=--align-only
if [[ ${1:-} == --check-start ]]; then alignment=--validate-start; fi
JAR_BLUE_FIXED_ROUTE="$route" JAR_BLUE_MAP="$map" JAR_MISSION_CONFIG="$mission" \
  bash "$repo/start_blue_teach.sh" "$alignment"
if [[ ${1:-} == --check-start ]]; then exit 0; fi
bash "$repo/start_mission.sh" "mission_params:=$mission" "map:=$map"
