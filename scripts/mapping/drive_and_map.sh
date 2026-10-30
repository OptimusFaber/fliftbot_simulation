#!/usr/bin/env bash
# Manual exploration: SLAM map in RViz + lidar npz logging.
#
# Usage:
#   SIM_SCENE=warehouse SIM_LIDAR=pandar ./scripts/mapping/drive_and_map.sh [duration_s] [output_dir] [sample_hz]
#   ./scripts/mapping/drive_and_map.sh 0 "$ROS_DATA_ROOT/recordings/sim/DATE/warehouse_pandar_run_TIME"
#   ./scripts/mapping/drive_and_map.sh --no-record          # map only, no lidar log
#
# Terminals:
#   1: ./scripts/simulator/gazebo.sh
#   2: ./scripts/simulator/build.sh
#   3: ./scripts/mapping/drive_and_map.sh
#   4: ./scripts/simulator/teleop.sh
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RECORD=1
if [[ "${1:-}" == "--no-record" ]]; then
  RECORD=0
  shift
fi

DURATION="${1:-0}"
SAMPLE_HZ="${3:-${SAMPLE_HZ:-0.0}}"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u

# shellcheck source=/dev/null
source "${ROOT}/scripts/simulator/ros_preflight.sh"
if ! _odom_live 2>/dev/null; then
  echo "ERROR: no /odom — start ./scripts/simulator/gazebo.sh and ./scripts/simulator/build.sh first."
  exit 1
fi

_load_sim_state
SCENE="${SIM_SCENE}"
LIDAR="${SIM_LIDAR}"
OUT="${2:-$(_maps_run_dir sim "${SCENE}" "${LIDAR}")}"
mkdir -p "${OUT}"
_write_lidar_metadata "${OUT}" "${LIDAR}"

echo "SLAM + RViz (fixed frame: map)"
if [[ "${RECORD}" -eq 1 ]]; then
  echo "Lidar logging ON → ${OUT}/"
  echo "  horizon/*.npz + encoder.jsonl + odom.jsonl + drive_path.jsonl (duration_s=${DURATION}, 0=until Ctrl+C)"
  echo "  Ctrl+C stops recording cleanly (flushes path + encoder)."
  echo "  Replay later: ./scripts/mapping/replay_path.sh ${OUT}/drive_path.jsonl"
else
  echo "Lidar logging OFF (--no-record)"
fi
echo "Drive: ./scripts/simulator/teleop.sh"
echo "Save map to ros-data/results: ./scripts/mapping/save_map.sh ${OUT}"
echo ""

exec ros2 launch fliftbot_sim mapping_explore.launch.py \
  record_lidar:=$( [[ "${RECORD}" -eq 1 ]] && echo true || echo false ) \
  duration_s:=${DURATION} \
  sample_hz:=${SAMPLE_HZ} \
  lidar_type:=${LIDAR} \
  output_dir:=${OUT}
