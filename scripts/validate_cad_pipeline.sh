#!/usr/bin/env bash
# Complete simulation survey followed by delivery with that measured bundle.
set -eo pipefail
repo=$(cd -- "$(dirname -- "$0")/.." && pwd)
run_root=$(realpath -m -- "${1:?Usage: validate_cad_pipeline.sh /absolute/NEW_run_directory}")
[[ ! -e "$run_root" ]] || { echo "Output already exists: $run_root"; exit 1; }
mkdir -p -- "$run_root"
source /opt/ros/jazzy/setup.bash
source "$repo/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${MAPPING_ROS_DOMAIN_ID:-76}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="mapping_$(basename -- "$run_root")"
export LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=offscreen LP_NUM_THREADS=4
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 "$repo/scripts/auto_map.py" --mode sim --record --output "$run_root/mapping" >"$run_root/mapping.log" 2>&1
python3 "$repo/scripts/validate_sim.py" --mode native --record --domain "${MISSION_ROS_DOMAIN_ID:-73}" \
    --timeout 1600 --map "$run_root/mapping/game.yaml" \
    --self-filter-profile "$run_root/mapping/game.self_filter.yaml" \
    --output "$run_root/transport" >"$run_root/transport.log" 2>&1
echo "Accepted measured-map pipeline. Videos: $run_root/mapping/mapping.mp4 and $run_root/transport/mission.mp4"
