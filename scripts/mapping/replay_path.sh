#!/usr/bin/env bash
# Replay a recorded drive path or imported real-room nav GT JSONL.
#
# Usage:
#   ./scripts/mapping/replay_path.sh path/to/drive_path.jsonl
#   ./scripts/mapping/replay_path.sh "$ROS_DATA_ROOT/recordings/sim/DATE/SCENE_LIDAR_run_TIME/drive_path.jsonl"
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PATH_FILE="${1:?usage: $0 <drive_path.jsonl>}"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u

if [[ ! -f "${PATH_FILE}" ]]; then
  echo "ERROR: file not found: ${PATH_FILE}"
  exit 1
fi

echo "Replaying ${PATH_FILE}"
echo "  mode=track — follow room-GT nav (x,y); speed from enc_v"
echo "  Ctrl+C to stop"
echo ""

"$(dirname "${BASH_SOURCE[0]}")/reset_to_path_start.sh" "${PATH_FILE}"
sleep 1

exec ros2 run fliftbot_sim replay_drive_path --ros-args \
  -p use_sim_time:=true \
  -p "path_file:=${PATH_FILE}" \
  -p mode:=track \
  -p linear_speed:=0.70 \
  -p angular_speed:=0.50 \
  -p allow_reverse:=true \
  -p max_cross_track_m:=0.35 \
  -p stall_s:=12.0
