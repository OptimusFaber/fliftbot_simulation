#!/usr/bin/env bash
# Record lidar + encoder while automatically replaying a drive_path.jsonl.
#
# Prerequisites (separate terminals):
#   1: ./scripts/simulator/gazebo.sh
#   2: ./scripts/simulator/build.sh
#
# Usage:
#   ./replay_and_record.sh /path/to/drive_path.jsonl
#   ./replay_and_record.sh /path/to/drive_path.jsonl OUTPUT_DIR SAMPLE_HZ
#
# After replay finishes, build the map:
#   ./fliftbot_mapping/scripts/mapping/map_build.sh --run-dir "$ROS_DATA_ROOT/recordings/sim/DATE/SCENE_LIDAR_run_TIME"
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PATH_FILE="${1:?usage: $0 <drive_path.jsonl> [output_dir]}"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u

# shellcheck source=/dev/null
source "${ROOT}/scripts/simulator/ros_preflight.sh"
_load_sim_state
SCENE="${SIM_SCENE}"
LIDAR="${SIM_LIDAR}"
OUT="${2:-$(_maps_run_dir sim "${SCENE}" "${LIDAR}")}"
SAMPLE_HZ="${3:-${SAMPLE_HZ:-0.0}}"

if [[ ! -f "${PATH_FILE}" ]]; then
  echo "ERROR: path file not found: ${PATH_FILE}"
  exit 1
fi

if ! _gazebo_live 2>/dev/null; then
  echo "ERROR: Gazebo not running — start ./scripts/simulator/gazebo.sh first."
  exit 1
fi
if ! _odom_live 2>/dev/null; then
  echo "ERROR: /odom not publishing — start ./scripts/simulator/build.sh first."
  exit 1
fi

mkdir -p "${OUT}"
_write_lidar_metadata "${OUT}" "${LIDAR}"
echo "Recording lidar + odom → ${OUT}/"
echo "Replaying ${PATH_FILE}"
echo ""

COLLECT_PID=""
cleanup() {
  if [[ -n "${COLLECT_PID}" ]] && kill -0 "${COLLECT_PID}" 2>/dev/null; then
    kill "${COLLECT_PID}" 2>/dev/null || true
    wait "${COLLECT_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

ros2 run fliftbot_sim collect_lidar_frames --ros-args \
  -p use_sim_time:=true \
  -p "output_dir:=${OUT}" \
  -p duration_s:=0.0 \
  -p "map_cameras:=[up]" \
  -p "sample_hz:=${SAMPLE_HZ}" &
COLLECT_PID=$!

echo "Waiting 4 s for collectors..."
sleep 4

echo "Starting path replay..."
"${ROOT}/scripts/mapping/reset_to_path_start.sh" "${PATH_FILE}"
sleep 1
set +e
ros2 run fliftbot_sim replay_drive_path --ros-args \
  -p use_sim_time:=true \
  -p "path_file:=${PATH_FILE}" \
  -p mode:="${REPLAY_MODE:-track}" \
  -p linear_speed:="${LINEAR_SPEED:-0.55}" \
  -p angular_speed:="${ANGULAR_SPEED:-0.15}" \
  -p max_cross_track_m:="${MAX_CROSS_TRACK_M:-1.00}" \
  -p stall_s:="${STALL_S:-6.0}" \
  -p pose_correct_gain:="${POSE_CORRECT_GAIN:-0.28}" \
  -p yaw_gain:="${YAW_GAIN:-0.35}" \
  -p yaw_deadband_deg:="${YAW_DEADBAND_DEG:-4.0}" \
  -p cmd_lpf:="${CMD_LPF:-0.45}" \
  -p cte_gain:="${CTE_GAIN:-1.1}" \
  -p max_steer_correct_deg:="${MAX_STEER_CORRECT_DEG:-8.0}" \
  -p lag_pause_m:="${LAG_PAUSE_M:-0.45}" \
  -p allow_reverse:="${ALLOW_REVERSE:-false}"
REPLAY_RC=$?
set -e

echo ""
echo "Replay exit code: ${REPLAY_RC}"
echo "Stopping collectors..."
cleanup
COLLECT_PID=""
trap - EXIT INT TERM

NFRAMES=$(find "${OUT}/horizon" -maxdepth 1 -name '[0-9][0-9][0-9][0-9][0-9]_*.npz' 2>/dev/null | wc -l | tr -d ' ')
if [[ "${NFRAMES}" == "0" ]]; then
  NFRAMES=$(find "${OUT}" -maxdepth 1 -name '[0-9][0-9][0-9][0-9][0-9]_*.json' 2>/dev/null | wc -l | tr -d ' ')
fi
echo "Recorded ${NFRAMES} lidar frames → ${OUT}/"
if [[ -f "${OUT}/encoder.jsonl" ]]; then
  ENC_N=$(wc -l < "${OUT}/encoder.jsonl" | tr -d ' ')
  echo "encoder.jsonl lines: ${ENC_N}"
fi
DP_N=$(wc -l < "${PATH_FILE}" | tr -d ' ')
echo "input drive_path.jsonl lines: ${DP_N}"
echo ""
echo "Build map:"
echo "  ./fliftbot_mapping/scripts/mapping/map_build.sh --run-dir ${OUT} --cameras up"
echo "  (new runs: horizon/*.npz ; old JSON runs still work)"
