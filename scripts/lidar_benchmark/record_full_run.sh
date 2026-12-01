#!/usr/bin/env bash
# Record a manually driven route: GT, two lower scans, camera video, wheel feedback.
set -euo pipefail
export PYTHONNOUSERSITE=1

BENCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${BENCH_DIR}/../../.." && pwd)"
ROOT="${WS_ROOT}/fliftbot_sim"
source "${ROOT}/scripts/simulator/ros_preflight.sh"
_load_sim_state
OUT="${1:-${WS_ROOT}/ros-data/results/sim/${SIM_SCENE}_lower_lidar_full_$(date +%Y%m%d_%H%M%S)}"
[[ ! -e "${OUT}" ]] || { echo "Output already exists: ${OUT}" >&2; exit 2; }
set +u
source /opt/ros/humble/setup.bash
[[ -f "${WS_ROOT}/install/setup.bash" ]] || { echo "Build the ROS workspace first" >&2; exit 2; }
source "${WS_ROOT}/install/setup.bash"
set -u

for topic in /odom /lidar_left/scan /lidar_right/scan /wheel_odometry /camera_up/image; do
  publishers="$(ros2 topic info "${topic}" 2>/dev/null | awk '/Publisher count/ {print $3}')"
  [[ "${publishers:-0}" -ge 1 ]] || { echo "No publisher on ${topic}; check ./sim.sh up ${SIM_SCENE} ${SIM_LIDAR}" >&2; exit 3; }
done

mkdir -p "${OUT}/camera"
cat > "${OUT}/camera/recording.json" <<EOF
{
  "schema": "fliftbot.recording.v1",
  "sensor": "simulated_lower_lidars_and_ceiling_camera",
  "odometry_source": "gazebo_measured_wheel_odometry",
  "clock": "ROS/Gazebo simulation time",
  "note": "CSV and video sidecars follow the real capture format; image calibration comes from the Gazebo SDF"
}
EOF
cat > "${OUT}/recording_manifest.json" <<EOF
{
  "format": "fliftbot.sim.lower_lidar_full_run.v1",
  "scene": "${SIM_SCENE}",
  "upper_lidar_configuration": "${SIM_LIDAR}",
  "clock": "ROS/Gazebo simulation time from message stamps",
  "gt": "run.jsonl (kind=gt, topic=/odom)",
  "lower_lidars": "run.jsonl (kind=left/right)",
  "camera": "camera/nav_video_000.mp4",
  "camera_timestamps": "camera/frame_timestamps.csv",
  "wheel": "camera/wheel_encoder_data.csv",
  "wheel_source": "measured /wheel_odometry, not /cmd_vel"
}
EOF

camera_exec="$(ros2 pkg prefix fliftbot_sim)/lib/fliftbot_sim/ceiling_camera_recorder"
"${camera_exec}" --ros-args \
  -p output_dir:="${OUT}/camera" \
  -p video_filename:=nav_video_000.mp4 &
camera_pid=$!
# Give the camera/wheel node time to subscribe before scan recording starts,
# so its encoder samples cover the first paired scan.
sleep 1
kill -0 "${camera_pid}" 2>/dev/null || { echo "Camera recorder exited during startup" >&2; exit 4; }
"${BENCH_DIR}/bench.sh" record --output "${OUT}/run.jsonl" \
  --duration 0 --wall-timeout 0 &
lidar_pid=$!

stop_recorders() {
  trap - INT TERM EXIT
  kill -INT "${camera_pid}" "${lidar_pid}" 2>/dev/null || true
  for _ in {1..100}; do
    if ! kill -0 "${camera_pid}" 2>/dev/null && ! kill -0 "${lidar_pid}" 2>/dev/null; then break; fi
    sleep 0.1
  done
  if kill -0 "${camera_pid}" 2>/dev/null || kill -0 "${lidar_pid}" 2>/dev/null; then
    kill -TERM "${camera_pid}" "${lidar_pid}" 2>/dev/null || true
  fi
  wait "${camera_pid}" 2>/dev/null || true
  wait "${lidar_pid}" 2>/dev/null || true
}
trap stop_recorders INT TERM EXIT
echo "Recording to ${OUT}; drive with ./sim.sh teleop; Ctrl+C to finish."
set +e
wait -n "${camera_pid}" "${lidar_pid}"
status=$?
set -e
stop_recorders
trap - EXIT
echo "Saved: ${OUT}"
exit "${status}"
