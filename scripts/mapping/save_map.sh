#!/bin/bash
# Save SLAM Toolbox occupancy + pose graph into the current ros-data recording.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u
# shellcheck source=/dev/null
source "${ROOT}/scripts/simulator/ros_preflight.sh"

_load_sim_state
SCENE="${SIM_SCENE}"
LIDAR="${SIM_LIDAR}"
SOURCE_RUN="${1:-$(_maps_run_dir sim "${SCENE}" "${LIDAR}")}"
MAP_DIR="$(_results_dir_for_run "${SOURCE_RUN}")"
mkdir -p "${MAP_DIR}"
_write_lidar_metadata "${MAP_DIR}" "${LIDAR}"
MAP_NAME="${MAP_DIR}/map"
SERIALIZED_NAME="${MAP_DIR}/map_serialized"

echo "Saving occupancy map → ${MAP_NAME}.pgm / .yaml"
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '${MAP_NAME}'}}"

if [ $? -eq 0 ]; then
    echo "Map saved: ${MAP_NAME}.pgm and ${MAP_NAME}.yaml"
else
    echo "Failed to save occupancy map"
    exit 1
fi

echo ""
echo "Saving serialized pose graph → ${SERIALIZED_NAME}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '${SERIALIZED_NAME}'}"

if [ $? -eq 0 ]; then
    echo "Pose graph saved: ${SERIALIZED_NAME}.posegraph and ${SERIALIZED_NAME}.data"
else
    echo "Failed to save pose graph"
    exit 1
fi

echo ""
echo "Files:"
ls -lh "${MAP_NAME}".* 2>/dev/null
ls -lh "${SERIALIZED_NAME}".* 2>/dev/null
