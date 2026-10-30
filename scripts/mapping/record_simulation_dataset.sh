#!/usr/bin/env bash
# Record one synchronized simulation dataset from an already running Gazebo.
#
# Usage:
#   ./fliftbot_simulation/scripts/mapping/record_simulation_dataset.sh
#   ./fliftbot_simulation/scripts/mapping/record_simulation_dataset.sh 20 10
#   ./fliftbot_simulation/scripts/mapping/record_simulation_dataset.sh 20 10 /path/to/run 60
#
# Arguments: WHEEL_HZ CAMERA_HZ [OUTPUT_DIR] [DURATION_S]
set -eo pipefail
export PYTHONNOUSERSITE=1

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS_ROOT="$(cd "${ROOT}/.." && pwd)"

# shellcheck source=scripts/simulator/ros_preflight.sh
source "${ROOT}/scripts/simulator/ros_preflight.sh"
_load_sim_state

WHEEL_HZ="${1:-20}"
CAMERA_HZ="${2:-10}"
OUT="${3:-$(_maps_run_dir sim "${SIM_SCENE}" "${SIM_LIDAR}")}"
DURATION_S="${4:-0}"
RUNTIME_ENV="$(_ros_data_root)/.runtime/simulation.env"
SOURCE_WHEEL_HZ="$(awk -F= '$1 == "ODOM_RATE" {print $2; exit}' "${RUNTIME_ENV}" 2>/dev/null || true)"
SOURCE_CAMERA_HZ=10
SOURCE_LIDAR_HZ="$(awk -F= '$1 == "LIDAR_RATE" {print $2; exit}' "${RUNTIME_ENV}" 2>/dev/null || true)"
SOURCE_WHEEL_HZ="${SOURCE_WHEEL_HZ:-20}"
SOURCE_LIDAR_HZ="${SOURCE_LIDAR_HZ:-10}"

is_positive_number() {
  [[ "$1" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ ]] \
    && awk -v value="$1" 'BEGIN {exit !(value > 0)}'
}

if ! is_positive_number "${WHEEL_HZ}"; then
  echo "ERROR: WHEEL_HZ must be positive (got ${WHEEL_HZ})" >&2
  exit 2
fi
if ! is_positive_number "${CAMERA_HZ}"; then
  echo "ERROR: CAMERA_HZ must be positive (got ${CAMERA_HZ})" >&2
  exit 2
fi
if ! [[ "${DURATION_S}" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ ]]; then
  echo "ERROR: DURATION_S must be >= 0 (got ${DURATION_S})" >&2
  exit 2
fi
if ! awk -v requested="${WHEEL_HZ}" -v source="${SOURCE_WHEEL_HZ}" \
    'BEGIN {exit !(requested <= source)}'; then
  echo "ERROR: requested wheel rate ${WHEEL_HZ} Hz exceeds running bridge rate ${SOURCE_WHEEL_HZ} Hz." >&2
  echo "Restart Gazebo/bridges with: gazebo.sh --odom-rate ${WHEEL_HZ}" >&2
  exit 2
fi
if ! awk -v requested="${CAMERA_HZ}" -v source="${SOURCE_CAMERA_HZ}" \
    'BEGIN {exit !(requested <= source)}'; then
  echo "ERROR: requested camera rate ${CAMERA_HZ} Hz exceeds camera SDF rate ${SOURCE_CAMERA_HZ} Hz." >&2
  exit 2
fi

# ROS 2 parameter overrides preserve YAML scalar types.  These nodes declare
# rates and duration as DOUBLE, so always pass an explicit decimal value.
WHEEL_PARAM="$(awk -v value="${WHEEL_HZ}" 'BEGIN {printf "%.9f", value}')"
CAMERA_PARAM="$(awk -v value="${CAMERA_HZ}" 'BEGIN {printf "%.9f", value}')"
LIDAR_PARAM="$(awk -v value="${SOURCE_LIDAR_HZ}" 'BEGIN {printf "%.9f", value}')"
DURATION_PARAM="$(awk -v value="${DURATION_S}" 'BEGIN {printf "%.9f", value}')"
if [[ -e "${OUT}" ]] && find "${OUT}" -mindepth 1 -print -quit 2>/dev/null | grep -q .; then
  echo "ERROR: output directory is not empty: ${OUT}" >&2
  exit 2
fi

set +u
source /opt/ros/humble/setup.bash
if [[ ! -f "${WS_ROOT}/install/setup.bash" ]]; then
  echo "ERROR: workspace is not built. Run:" >&2
  echo "  ./fliftbot_simulation/scripts/simulator/build.sh" >&2
  exit 2
fi
source "${WS_ROOT}/install/setup.bash"
set -u

require_topic() {
  local topic="$1"
  local publishers
  publishers="$(ros2 topic info "${topic}" 2>/dev/null | awk '/Publisher count/ {print $3}')"
  if [[ "${publishers:-0}" -lt 1 ]]; then
    echo "ERROR: ${topic} has no publisher. Start gazebo.sh and bridges.sh first." >&2
    exit 3
  fi
}

require_topic /wheel_odometry
require_topic /camera_up/image
require_topic /lidar_top/scan

mkdir -p "${OUT}/lidar" "${OUT}/camera"
cat > "${OUT}/recording_manifest.json" <<EOF
{
  "format": "fliftbot.sim.multisensor_recording.v1",
  "scene": "${SIM_SCENE}",
  "lidar": "${SIM_LIDAR}",
  "lidar_source_hz": ${SOURCE_LIDAR_HZ},
  "wheel_record_hz": ${WHEEL_HZ},
  "camera_record_hz": ${CAMERA_HZ},
  "clock": "ROS/Gazebo simulation time",
  "lidar_directory": "lidar",
  "camera_directory": "camera"
}
EOF

echo "Recording simulation dataset"
echo "  scene:   ${SIM_SCENE}"
echo "  lidar:   ${SIM_LIDAR} (${SOURCE_LIDAR_HZ} Hz source)"
echo "  wheel:   ${WHEEL_HZ} Hz, measured joint feedback"
echo "  camera:  ${CAMERA_HZ} Hz, /camera_up/image"
echo "  output:  ${OUT}"
if awk -v value="${DURATION_S}" 'BEGIN {exit !(value > 0)}'; then
  echo "  duration: ${DURATION_S} s of simulation time"
else
  echo "  stop:     Ctrl+C"
fi

# Run the installed entry points directly so signals reach the recording nodes,
# rather than a background `ros2 run` parent that can ignore SIGINT.
SIM_EXECUTABLES="$(ros2 pkg prefix fliftbot_sim)/lib/fliftbot_sim"
"${SIM_EXECUTABLES}/collect_lidar_frames" --ros-args \
  -p output_dir:="${OUT}/lidar" \
  -p lidar_type:="${SIM_LIDAR}" \
  -p expected_lidar_hz:="${LIDAR_PARAM}" \
  -p sample_hz:="${LIDAR_PARAM}" \
  -p encoder_sample_hz:="${WHEEL_PARAM}" \
  -p odom_sample_hz:="${WHEEL_PARAM}" \
  -p duration_s:="${DURATION_PARAM}" &
LIDAR_PID=$!

"${SIM_EXECUTABLES}/ceiling_camera_recorder" --ros-args \
  -p output_dir:="${OUT}/camera" \
  -p camera_hz:="${CAMERA_PARAM}" \
  -p wheel_hz:="${WHEEL_PARAM}" \
  -p duration_s:="${DURATION_PARAM}" &
CAMERA_PID=$!
STOP_FAILED=0

stop_recorders() {
  trap - INT TERM EXIT
  kill -INT "${LIDAR_PID}" "${CAMERA_PID}" 2>/dev/null || true
  for _ in {1..100}; do
    if ! kill -0 "${LIDAR_PID}" 2>/dev/null && ! kill -0 "${CAMERA_PID}" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  kill -TERM "${LIDAR_PID}" "${CAMERA_PID}" 2>/dev/null || true
  for _ in {1..50}; do
    if ! kill -0 "${LIDAR_PID}" 2>/dev/null && ! kill -0 "${CAMERA_PID}" 2>/dev/null; then
      break
    fi
    sleep 0.1
  done
  if kill -0 "${LIDAR_PID}" 2>/dev/null || kill -0 "${CAMERA_PID}" 2>/dev/null; then
    echo "ERROR: a recorder failed to stop cleanly" >&2
    STOP_FAILED=1
    kill -KILL "${LIDAR_PID}" "${CAMERA_PID}" 2>/dev/null || true
  fi
  wait "${LIDAR_PID}" 2>/dev/null || true
  wait "${CAMERA_PID}" 2>/dev/null || true
}
trap stop_recorders INT TERM EXIT

set +e
wait -n "${LIDAR_PID}" "${CAMERA_PID}"
STATUS=$?
set -e
stop_recorders
trap - EXIT
if [[ "${STOP_FAILED}" == 1 && "${STATUS}" == 0 ]]; then
  STATUS=1
fi

echo "Recording finished: ${OUT}"
exit "${STATUS}"
