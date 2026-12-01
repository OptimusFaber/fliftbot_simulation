#!/usr/bin/env bash
# Upward dataset-camera viewer. Requires gazebo.sh + bridges.sh.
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

# shellcheck source=/dev/null
source "${ROOT}/scripts/simulator/gz_transport.sh"

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

if [[ "${XDG_SESSION_TYPE:-}" == "wayland" && -z "${QT_QPA_PLATFORM:-}" ]]; then
  export QT_QPA_PLATFORM=xcb
fi

echo "Upward camera viewer (rqt):"
echo "  /camera_up/image"
echo ""

ros2 run rqt_image_view rqt_image_view /camera_up/image
