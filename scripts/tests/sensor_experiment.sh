#!/usr/bin/env bash
# Sensor logging experiment: patrol + lidar JSON + encoder.jsonl.
#
# Usage:
#   ./start_robot.sh [duration_s] [output_dir]
#   ./start_robot.sh 60 "$ROS_DATA_ROOT/recordings/sim/DATE/warehouse_pandar_run_TIME"
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DURATION="${1:-120}"
STAMP="$(date +%Y%m%d_%H%M%S)"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash"
set -u

# shellcheck source=scripts/simulator/ros_preflight.sh
source "${ROOT}/scripts/simulator/ros_preflight.sh"

_load_sim_state
OUT="${2:-$(_maps_run_dir sim "${SIM_SCENE}" "${SIM_LIDAR}")}"
mkdir -p "${OUT}"
_write_lidar_metadata "${OUT}" "${SIM_LIDAR}"
LOG_DIR="${OUT}/logs"
BRIDGES_LOG="${LOG_DIR}/bridges.log"
mkdir -p "${LOG_DIR}"

export FLIFLTBOT_WS="${ROOT}"
export PYTHONNOUSERSITE=1
WRAPPER_LOG="${LOG_DIR}/sensor_run_${STAMP}.log"

echo "Sensor logging experiment"
echo "  duration   = ${DURATION}s"
echo "  output_dir = ${OUT}"
echo "  log        = ${WRAPPER_LOG}"
echo ""
echo "RViz (optional, separate terminal): ./fliftbot_simulation/scripts/simulator/view_lidars.sh"
echo ""

if ! _gazebo_live; then
  echo "ERROR: Gazebo is not running."
  echo "  Terminal 1: ./fliftbot_simulation/scripts/simulator/gazebo.sh"
  exit 1
fi

if ! _ensure_bridges; then
  echo ""
  echo "ERROR: /odom still not publishing."
  echo "  Terminal 1: ./fliftbot_simulation/scripts/simulator/gazebo.sh   (keep open)"
  echo "  Terminal 2: ./fliftbot_simulation/scripts/simulator/build.sh    (keep open — builds + bridges)"
  echo "  Or reset bridges: pkill -f gazebo_ros_bridges; ./fliftbot_simulation/scripts/simulator/build.sh"
  echo "  bridges log: ${BRIDGES_LOG}"
  exit 1
fi

if ! _lidar_live; then
  echo "WARN: /lidar_top/scan slow — continuing..."
fi

echo "Preflight OK (gazebo + /odom)."
echo ""

{
  echo "=== sensor experiment ${STAMP} duration=${DURATION} out=${OUT} ==="
  ros2 launch fliftbot_sim sensor_logging_experiment.launch.py \
    duration_s:=${DURATION}.0 \
    output_dir:=${OUT}
} 2>&1 | tee -a "${WRAPPER_LOG}"
