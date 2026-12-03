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
  record-benchmark) exec "${ROOT}/scripts/lidar_benchmark/record_full_run.sh" "$@" ;;
  compare-benchmark) exec "${ROOT}/scripts/lidar_benchmark/bench.sh" compare "$@" ;;
  compare-all) exec "${ROOT}/scripts/lidar_benchmark/compare_all.sh" "$@" ;;
  replay) exec "${ROOT}/scripts/mapping/replay_real_gt.sh" "$@" ;;
  maps) find "${ROOT}/simulation/maps" -name manifest.yaml -print ;;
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
    exec /usr/bin/python3 "${ROOT}/scripts/simulator/check_runtime.py" "$@"
    ;;
  help|-h|--help)
    cat <<'EOF'
Usage: ./sim.sh COMMAND [arguments]
  build                         Build the standalone ROS package
  up [MAP] [LIDAR] [options]     Gazebo + bridges; Ctrl+C stops both
       --headless               Server only (GPU sensors still need rendering)
       --lidar-rate 10|20|25     25 Hz is dephan_stick only
       --odom-rate 10|20
       --duration SECONDS       Stop after SECONDS of wall time after readiness
  teleop                        Keyboard control in a second terminal
  record [WHEEL_HZ CAMERA_HZ [OUTPUT_DIR [DURATION_S]]]
  record-benchmark [OUTPUT_DIR] Record both lower scans, GT, measured wheel, camera video
  compare-benchmark SCANS.bin --output DIR  Compare lidar methods and wheel odometry
  compare-all SCANS.bin [DIR]    Also replay four experimental rough variants
  replay [TRACK.jsonl]           Bundled room GT replay (room world required)
  check [--timeout SECONDS]      Require clock, odom, cameras, lower lidars, wheel
  maps                          List all maps and calibration worlds
  gazebo|bridges                Separate terminals (compatible old workflow)

Maps: warehouse, room (alias real_room), bs (measured BS), bs_new (BS Hybrid v2), bs_v21 (winding machine + clear exit), bs_legacy, bs_new_workcell, tver_agro, test_polygon
Upper config: none, dephan_stick, rplidar (platform mount), rplidar_old, pandar.
Defaults: warehouse / rplidar_old / 10 Hz / odom 20 Hz.
EOF
    ;;
  *) echo "Unknown command: ${COMMAND}. See ./sim.sh help" >&2; exit 2 ;;
esac
