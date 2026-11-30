#!/usr/bin/env bash
set -euo pipefail
output=${1:?Usage: save_map.sh /absolute/path/map [true|false] [self_filter.yaml]}
sim=${2:-false}
profile=${3:-$HOME/.config/jackandros/self_filter.yaml}
if [[ $# -ge 3 ]]; then test -s "$profile"; fi
mkdir -p "$(dirname "$output")"
ros2 run nav2_map_server map_saver_cli -f "$output" --ros-args -p use_sim_time:="$sim" -p save_map_timeout:=15.0
test -s "$output.yaml" && test -s "$output.pgm"
if [[ -s "$profile" ]]; then
  if [[ ! "$profile" -ef "$output.self_filter.yaml" ]]; then cp -- "$profile" "$output.self_filter.yaml"; fi
  echo "Saved reusable body-return calibration: $output.self_filter.yaml"
fi
echo "Saved $output.yaml. Stop SLAM before starting AMCL with this map."
