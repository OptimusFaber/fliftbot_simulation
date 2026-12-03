#!/usr/bin/env bash
set -eo pipefail
export PYTHONNOUSERSITE=1
BENCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
BENCH_BUILD="${BENCH_DIR}/../../../ros-data/.runtime/lidar_benchmark_build"
case "${1:-help}" in
 build)
  cmake -S "${BENCH_DIR}" -B "${BENCH_BUILD}" -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3
  cmake --build "${BENCH_BUILD}" -j2
  ;;
 record)
  shift
  exec /usr/bin/python3 "${BENCH_DIR}/record.py" "$@"
  ;;
 compare)
  shift
  if [[ ! -x "${BENCH_BUILD}/rf2o_offline" ]]; then "$0" build; fi
  exec /usr/bin/python3 "${BENCH_DIR}/compare.py" "$@" --rf2o "${BENCH_BUILD}/rf2o_offline"
  ;;
 *)
  echo "bench.sh build"
  echo "bench.sh record --binary-output NEW/lidar_scans.bin --gt-output NEW/gt_trajectory.csv [--duration 42]"
  echo "bench.sh compare NEW/lidar_scans.bin --output NEW/report"
  ;;
esac
