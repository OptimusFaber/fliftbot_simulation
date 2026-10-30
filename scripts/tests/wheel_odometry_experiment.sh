#!/usr/bin/env bash
# Run deterministic wheel-model calibration against Gazebo /odom.
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS_ROOT="$(cd "${ROOT}/.." && pwd)"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="${1:-${WS_ROOT}/ros-data/results/sim/wheel_odometry_experiments/${STAMP}}"

set +u
source /opt/ros/humble/setup.bash
source "${WS_ROOT}/install/setup.bash"
set -u

if ! ros2 topic list | grep -qx '/odom'; then
  echo "ERROR: /odom is unavailable. Start Gazebo and bridges first:" >&2
  echo "  ./fliftbot_simulation/scripts/simulator/gazebo.sh wheel_calibration 2d" >&2
  echo "  ./fliftbot_simulation/scripts/simulator/bridges.sh" >&2
  exit 1
fi
if ! ros2 topic list | grep -qx '/wheel_odometry'; then
  echo "ERROR: /wheel_odometry is unavailable; bridges.launch.py is not running." >&2
  exit 1
fi

mkdir -p "${OUT}"
echo "Wheel odometry experiment → ${OUT}"
ros2 run fliftbot_sim wheel_odometry_experiment --ros-args \
  -p output_dir:="${OUT}" \
  -p use_sim_time:=true
echo "Summary: ${OUT}/summary.json"
