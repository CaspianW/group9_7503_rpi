#!/usr/bin/env bash
# Complete recorded comparison on the same immutable measured-map bundle.
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
root=$(realpath -m -- "${1:?Usage: compare_navigation.sh NEW_OUTPUT MAP_YAML SELF_FILTER_YAML}")
map=$(realpath -e -- "${2:?Measured map YAML required}")
profile=$(realpath -e -- "${3:?Mapping-stage self filter required}")
[[ ! -e "$root" ]] || { echo "Output already exists: $root"; exit 1; }
mkdir -p -- "$root"
source /opt/ros/jazzy/setup.bash
source "$repo/ros2_ws/install/setup.bash"
for controller in forward omni; do
    python3 "$repo/scripts/validate_sim.py" --mode native --controller-mode "$controller" \
        --domain "${ROS_DOMAIN_ID:-73}" --record --timeout 1800 --map "$map" \
        --self-filter-profile "$profile" --output "$root/$controller" >"$root/$controller.log" 2>&1
    ffmpeg -v error -i "$root/$controller/mission.mp4" -f null - >"$root/$controller/decode.log" 2>&1
done
python3 "$repo/scripts/compare_motion.py" "$root/forward" "$root/omni" --output "$root/comparison.json"
