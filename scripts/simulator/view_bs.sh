#!/usr/bin/env bash
# Standalone warehouse viewer; no robot, ROS, Fuel downloads or running-server cleanup.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export IGN_GAZEBO_RESOURCE_PATH="${ROOT}/simulation/models:${IGN_GAZEBO_RESOURCE_PATH:-}"
export GZ_SIM_RESOURCE_PATH="${IGN_GAZEBO_RESOURCE_PATH}"
export IGN_PARTITION="${IGN_PARTITION:-bs_view}"
export IGN_IP="${IGN_IP:-127.0.0.1}"
if [[ "${XDG_SESSION_TYPE:-}" == wayland && -z "${QT_QPA_PLATFORM:-}" ]]; then
  export QT_QPA_PLATFORM=xcb
fi
exec ign gazebo -r "${ROOT}/simulation/maps/bs/empty.sdf" "$@"
