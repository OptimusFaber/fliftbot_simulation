#!/usr/bin/env bash
# Open RViz + slam_toolbox map from top RPLIDAR C1.
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash"
set -u

echo "SLAM map in RViz (fixed frame: map). Manual drive: ./fliftbot_simulation/scripts/simulator/teleop.sh"
echo ""
ros2 launch fliftbot_sim view_map.launch.py
