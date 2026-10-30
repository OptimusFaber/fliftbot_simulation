#!/usr/bin/env bash
# Replay measured enc_v/enc_dgr from a real encoder.jsonl, starting at a
# room_real drive_path pose, and record lidar + wheel odometry.
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ENCODER_FILE="${1:?usage: $0 <encoder.jsonl> [drive_path.jsonl] [output_dir]}"
PATH_FILE="${2:-}"
OUT="${3:-}"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u

# shellcheck source=/dev/null
source "${ROOT}/scripts/simulator/ros_preflight.sh"
_load_sim_state
SCENE="${SIM_SCENE}"
LIDAR="${SIM_LIDAR}"
if [[ -z "${OUT}" ]]; then
  OUT="$(_maps_run_dir sim "${SCENE}" "${LIDAR}")"
fi

if [[ ! -f "${ENCODER_FILE}" ]]; then
  echo "ERROR: encoder file not found: ${ENCODER_FILE}"
  exit 1
fi
if ! _gazebo_live 2>/dev/null; then
  echo "ERROR: Gazebo not running — start ./scripts/simulator/gazebo.sh first."
  exit 1
fi
if ! _odom_live 2>/dev/null; then
  echo "ERROR: /odom not publishing — start ./scripts/simulator/bridges.sh first."
  exit 1
fi

mkdir -p "${OUT}"
_write_lidar_metadata "${OUT}" "${LIDAR}"
echo "Recording lidar + odom → ${OUT}/"
echo "Replaying encoder ${ENCODER_FILE}"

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
  -p "sample_hz:=${SAMPLE_HZ:-0.0}" &
COLLECT_PID=$!

echo "Waiting 4 s for collectors..."
sleep 4

if [[ -n "${PATH_FILE}" ]]; then
  "${ROOT}/scripts/mapping/reset_to_path_start.sh" "${PATH_FILE}"
  sleep 1
fi

set +e
ros2 run fliftbot_sim replay_real_encoder --ros-args \
  -p use_sim_time:=true \
  -p "encoder_file:=${ENCODER_FILE}" \
  -p "output_file:=${OUT}/encoder_replay.jsonl" \
  -p stationary_test_s:="${STATIONARY_TEST_S:-0.0}" \
  -p actuator_lookahead_s:="${ACTUATOR_LOOKAHEAD_S:-0.20}" \
  -p speed_sign:="${SPEED_SIGN:--1.0}"
REPLAY_RC=$?
set -e

echo ""
echo "Replay exit code: ${REPLAY_RC}"
echo "Stopping collectors..."
cleanup
COLLECT_PID=""
trap - EXIT INT TERM

NFRAMES=$(find "${OUT}/horizon" -maxdepth 1 -name '[0-9][0-9][0-9][0-9][0-9]_*.npz' 2>/dev/null | wc -l | tr -d ' ')
echo "Recorded ${NFRAMES} lidar frames → ${OUT}/"
if [[ -f "${OUT}/encoder.jsonl" ]]; then
  echo "encoder.jsonl lines: $(wc -l < "${OUT}/encoder.jsonl" | tr -d ' ')"
fi
echo "Build map:"
exit "${REPLAY_RC}"
echo "Build the recorded map with fliftbot_map_build; see fliftbot_lidar_nav/docs/pipeline.md"
