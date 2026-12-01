#!/usr/bin/env bash
# ROS ↔ Gazebo bridges (run in a separate terminal while gazebo.sh is active).
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DATA_ROOT="${ROS_DATA_ROOT:-$(cd "${ROOT}/.." && pwd)/ros-data}"
RUNTIME_ENV="${DATA_ROOT}/.runtime/simulation.env"

ODOM_RATE="${ODOM_RATE:-}"
SIM_LIDAR="${SIM_LIDAR:-}"
if [[ -z "${ODOM_RATE}" && -f "${RUNTIME_ENV}" ]]; then
  ODOM_RATE="$(awk -F= '$1 == "ODOM_RATE" {print $2; exit}' "${RUNTIME_ENV}")"
fi
if [[ -z "${SIM_LIDAR}" && -f "${RUNTIME_ENV}" ]]; then
  SIM_LIDAR="$(awk -F= '$1 == "SIM_LIDAR" {print $2; exit}' "${RUNTIME_ENV}")"
fi
ODOM_RATE="${ODOM_RATE:-20}"
SIM_LIDAR="${SIM_LIDAR:-rplidar_old}"
export SIM_LIDAR
export FLIFTBOT_SIM_MODEL="${ROOT}/simulation/models/.runtime/flifltbot/model.sdf"
if [[ "${ODOM_RATE}" != "10" && "${ODOM_RATE}" != "20" ]]; then
  echo "ODOM_RATE must be 10 or 20 (got ${ODOM_RATE})" >&2
  exit 1
fi

if pgrep -f '^/usr/bin/python3 /opt/ros/humble/bin/ros2 launch fliftbot_sim bridges.launch.py$' \
    >/dev/null 2>&1; then
  echo "ERROR: fliftbot_sim bridges are already running. Stop the old terminal with Ctrl+C first." >&2
  exit 1
fi

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash"
# shellcheck source=scripts/gz_transport.sh
source "${ROOT}/scripts/simulator/gz_transport.sh"
set -u
exec ros2 launch fliftbot_sim bridges.launch.py odom_rate_hz:="${ODOM_RATE}"
