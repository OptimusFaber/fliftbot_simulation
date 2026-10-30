#!/usr/bin/env bash
# Quick health check before ./start_bot.sh
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u
# shellcheck source=scripts/simulator/ros_preflight.sh
source "${ROOT}/scripts/simulator/ros_preflight.sh"

echo "=== flifltbot preflight ==="
if _gazebo_live; then echo "[OK]  Gazebo (/model/flifltbot/odometry)"; else echo "[FAIL] Gazebo — run ./fliftbot_simulation/scripts/simulator/gazebo.sh"; fi
if _odom_live; then echo "[OK]  /odom publishing"; else echo "[FAIL] /odom — run ./fliftbot_simulation/scripts/simulator/build.sh in terminal 2"; fi
if _lidar_live; then echo "[OK]  /lidar_top/scan publishing"; else echo "[WARN] /lidar_top/scan silent"; fi
n=$(_bridges_node_count)
echo "      flifltbot_bridge nodes: ${n}"
if [[ "${n}" -gt 1 ]]; then
  echo "[WARN] duplicate bridges — run: pkill -f gazebo_ros_bridges; ./fliftbot_simulation/scripts/simulator/build.sh"
fi
