#!/usr/bin/env bash
# Record lidar frames + encoder.jsonl (Gazebo + bridges must be running).
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u

# shellcheck source=/dev/null
source "${ROOT}/scripts/simulator/ros_preflight.sh"

_load_sim_state
SCENE="${SIM_SCENE}"
LIDAR="${SIM_LIDAR}"
OUT="${1:-$(_maps_run_dir sim "${SCENE}" "${LIDAR}")}"
DURATION="${2:-0}"

mkdir -p "${OUT}"
_write_lidar_metadata "${OUT}" "${LIDAR}"
echo "Recording to ${OUT} (duration_s=${DURATION})"
echo "Topics: /lidar_left/scan /lidar_right/scan /lidar_top/scan /lidar_top/points"
echo "Writes: ${OUT}/horizon/*.npz  ${OUT}/encoder.jsonl  ${OUT}/odom.jsonl"
echo "        (same npz layout as LiDAR-data/log_pandar40p_frames.py)"

ros2 run fliftbot_sim collect_lidar_frames --ros-args \
  -p "output_dir:=${OUT}" \
  -p "lidar_type:=${LIDAR}" \
  -p "duration_s:=${DURATION}"
