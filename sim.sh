#!/usr/bin/env bash
# Single source-checkout entry point for simulation workflows.
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
export FLIFTBOT_SIM_ROOT="${ROOT}"
export ROS_DATA_ROOT="${ROS_DATA_ROOT:-${ROOT}/../ros-data}"
COMMAND="${1:-help}"
[[ $# -gt 0 ]] && shift
case "${COMMAND}" in
  build) exec "${ROOT}/scripts/simulator/build.sh" "$@" ;;
  gazebo) exec "${ROOT}/scripts/simulator/gazebo.sh" "$@" ;;
  bridges) exec "${ROOT}/scripts/simulator/bridges.sh" "$@" ;;
  teleop) exec "${ROOT}/scripts/simulator/teleop.sh" "$@" ;;
  record) exec "${ROOT}/scripts/mapping/record_simulation_dataset.sh" "$@" ;;
  replay) exec "${ROOT}/scripts/mapping/replay_real_gt.sh" "$@" ;;
  maps) exec /usr/bin/python3 "${ROOT}/scripts/tests/verify_repository.py" --maps ;;
  verify) exec "${ROOT}/scripts/tests/verify.sh" "$@" ;;
  up|check)
    set +u
    source /opt/ros/humble/setup.bash
    if [[ ! -f "${ROOT}/../install/setup.bash" ]]; then
      echo "Build the simulator first: ${ROOT}/sim.sh build" >&2
      exit 2
    fi
    source "${ROOT}/../install/setup.bash"
    source "${ROOT}/scripts/simulator/gz_transport.sh"
    set -u
    if [[ "${COMMAND}" == up ]]; then
      exec /usr/bin/python3 "${ROOT}/scripts/simulator/run_simulation.py" "$@"
    fi
    exec /usr/bin/python3 "${ROOT}/scripts/tests/check_runtime.py" "$@"
    ;;
  help|-h|--help)
    cat <<'EOF'
Usage: ./sim.sh COMMAND [arguments]
  build                         Build the standalone ROS package
  up [MAP] [LIDAR] [options]     Gazebo + bridges; Ctrl+C stops both
       --headless               Server only (GPU sensors still need rendering)
       --lidar-rate 10|20|25     25 Hz is DePHAN only
       --odom-rate 10|20
       --duration SECONDS       Stop after SECONDS of wall time after readiness
  teleop                        Keyboard control in a second terminal
  record [WHEEL_HZ CAMERA_HZ [OUTPUT_DIR [DURATION_S]]]
  replay [TRACK.jsonl]           Bundled room GT replay (room world required)
  check [--timeout SECONDS]      Require live clock, odom, lidar, camera, wheel
  maps                          List all maps and calibration worlds
  verify                        Offline repository checks and regression tests
  gazebo|bridges                Separate terminals (compatible old workflow)

Maps: warehouse, room (alias real_room), bs, tver_agro, test_polygon
Lidars: 2d, dephan, pandar. Defaults: warehouse / 2d / 10 Hz / odom 20 Hz.
EOF
    ;;
  *) echo "Unknown command: ${COMMAND}. See ./sim.sh help" >&2; exit 2 ;;
esac
