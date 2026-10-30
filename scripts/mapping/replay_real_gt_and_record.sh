#!/usr/bin/env bash
# Replay the real_room GT track (same controller as replay_real_gt.sh)
# and record lidar + encoder + odom.
#
# Prerequisites (separate terminals):
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh room 2d
#   ./fliftbot_simulation/scripts/simulator/bridges.sh
#
# Usage:
#   ./fliftbot_simulation/scripts/mapping/replay_real_gt_and_record.sh
#   ./fliftbot_simulation/scripts/mapping/replay_real_gt_and_record.sh [track.jsonl] [output_dir]
set -eo pipefail
export PYTHONNOUSERSITE=1

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DATA_ROOT="${ROS_DATA_ROOT:-$(cd "${ROOT}/.." && pwd)/ros-data}"
TRACK="${1:-${ROOT}/data/real_room/nav_from_13801_enc.jsonl}"
RUNTIME_ENV="${DATA_ROOT}/.runtime/simulation.env"

if [[ ! -f "${RUNTIME_ENV}" ]] || ! grep -qx 'SIM_SCENE=room' "${RUNTIME_ENV}"; then
  echo 'ERROR: start Gazebo on real_room first:' >&2
  echo '  ./fliftbot_simulation/scripts/simulator/gazebo.sh room 2d' >&2
  exit 1
fi
if [[ ! -f "${TRACK}" ]]; then
  echo "ERROR: track not found: ${TRACK}" >&2
  exit 1
fi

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
SAMPLE_HZ="${SAMPLE_HZ:-0.0}"

if ! _gazebo_live 2>/dev/null; then
  echo "ERROR: Gazebo not running — start ./fliftbot_simulation/scripts/simulator/gazebo.sh room 2d" >&2
  exit 1
fi
if ! _odom_live 2>/dev/null; then
  echo "ERROR: /odom not publishing — start ./fliftbot_simulation/scripts/simulator/bridges.sh" >&2
  exit 1
fi

mkdir -p "${OUT}"
_write_lidar_metadata "${OUT}" "${LIDAR}"
printf '%s\n' "${OUT}" > "${OUT}/.run_dir"
echo "Recording lidar + odom → ${OUT}/"
echo "Replaying GT ${TRACK} (same params as replay_real_gt.sh)"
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

set +e
"${ROOT}/scripts/mapping/replay_path.sh" "${TRACK}"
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
  echo "encoder.jsonl lines: $(wc -l < "${OUT}/encoder.jsonl" | tr -d ' ')"
fi
echo "Build map:"
echo "  ./fliftbot_mapping/scripts/mapping/map_build.sh --run-dir ${OUT} --source sim --cameras up"
exit "${REPLAY_RC}"
