#!/usr/bin/env bash
# Smooth-steering variant. The stable replay_real_gt.sh is intentionally separate.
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

# Publishing /cmd_vel without rear_pivot_cmd_vel looks like a controller
# failure: commands are logged, but neither drive joint receives anything.
# Fail before resetting / starting the route and tell the operator what is
# missing instead of waiting for the 12 s stuck watchdog.
if ! ros2 topic info /cmd_vel 2>/dev/null \
    | grep -qE '^Subscription count: [1-9][0-9]*$'; then
  echo 'ERROR: /cmd_vel has no subscriber; the robot drive bridge is not running.' >&2
  echo 'Start it in a separate terminal:' >&2
  echo '  ./fliftbot_simulation/scripts/simulator/bridges.sh' >&2
  exit 1
fi

"${ROOT}/scripts/mapping/reset_to_path_start.sh" "${TRACK}"
sleep 1

exec ros2 run fliftbot_sim replay_drive_path_fixed --ros-args \
  -p use_sim_time:=true \
  -p "path_file:=${TRACK}" \
  -p mode:=track \
  -p linear_speed:=0.70 \
  -p angular_speed:=0.15 \
  -p allow_reverse:=true \
  -p max_cross_track_m:=0.35 \
  -p stall_s:=12.0
