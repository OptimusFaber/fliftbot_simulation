#!/usr/bin/env bash
# Replay the authoritative 2026-09-01 real-robot GT route in real_room.
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DATA_ROOT="${ROS_DATA_ROOT:-$(cd "${ROOT}/.." && pwd)/ros-data}"
TRACK="${1:-${ROOT}/data/real_room/nav_from_13801_enc.jsonl}"
RUNTIME_ENV="${DATA_ROOT}/.runtime/simulation.env"

if [[ ! -f "${RUNTIME_ENV}" ]] || ! grep -qx 'SIM_SCENE=room' "${RUNTIME_ENV}"; then
  echo 'ERROR: start Gazebo on real_room first:' >&2
  echo '  ./fliftbot_simulation/scripts/simulator/gazebo.sh room 2d' >&2
  exit 1
fi

exec "${ROOT}/scripts/mapping/replay_path.sh" "${TRACK}"
