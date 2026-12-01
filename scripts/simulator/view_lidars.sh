#!/usr/bin/env bash
# Open RViz2 for flifltbot lidars (requires ./fliftbot_simulation/scripts/simulator/build.sh running).
set -eo pipefail
export PYTHONNOUSERSITE=1
# ROS 2 Humble's rclpy binaries target system Python 3.10. Keep Conda's
# Python 3.14 ahead of /usr/bin out of the ROS CLI process.
export PATH="/usr/bin:/bin:/opt/ros/humble/bin:${PATH}"
unset PYTHONHOME PYTHONPATH VIRTUAL_ENV
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u

RVIZ_CFG="${ROOT}/simulation/config/sim/rviz/flifltbot_lidars.rviz"

echo "RViz2 config: ${RVIZ_CFG}"
echo "Fixed frame: base_footprint  (lidar rings around robot)"
echo "Camera: /camera_up/image (the only active camera sensor)"
echo "Lower lidars: /lidar_left/scan  /lidar_right/scan"
echo "Optional upper lidar: /lidar_top/scan"
echo ""
echo "Requires ./fliftbot_simulation/scripts/simulator/gazebo.sh + ./fliftbot_simulation/scripts/simulator/build.sh in other terminals."
echo "If scans missing: close RViz, run ./fliftbot_sim/sim.sh check, restart ./fliftbot_simulation/scripts/simulator/build.sh"
echo ""

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
exec ros2 run rviz2 rviz2 -d "${RVIZ_CFG}" --ros-args -p use_sim_time:=true
