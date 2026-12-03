#!/usr/bin/env bash
# Record a manually driven route: GT, two lower scans, camera video, wheel feedback.
set -euo pipefail
export PYTHONNOUSERSITE=1

BENCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${BENCH_DIR}/../../.." && pwd)"
ROOT="${WS_ROOT}/fliftbot_sim"
source "${ROOT}/scripts/simulator/ros_preflight.sh"
_load_sim_state
RUN_DAY="$(date +%Y%m%d)"
RUN_TIME="$(date +%H%M%S)"
OUT="${1:-$(_ros_data_root)/recordings/sim/${RUN_DAY}/${RUN_TIME}_${SIM_LIDAR}_${SIM_SCENE}_lower_lidar_full}"
[[ ! -e "${OUT}" ]] || { echo "Output already exists: ${OUT}" >&2; exit 2; }
set +u
source /opt/ros/humble/setup.bash
[[ -f "${WS_ROOT}/install/setup.bash" ]] || { echo "Build the ROS workspace first" >&2; exit 2; }
source "${WS_ROOT}/install/setup.bash"
set -u

for topic in /odom /lidar_left/scan /lidar_right/scan /wheel_odometry /camera_up/image; do
  publishers="$(ros2 topic info "${topic}" 2>/dev/null | awk '/Publisher count/ {print $3}')"
  [[ "${publishers:-0}" -ge 1 ]] || { echo "No publisher on ${topic}; check ./sim.sh up ${SIM_SCENE} ${SIM_LIDAR}" >&2; exit 3; }
  echo "Waiting for a live sample on ${topic}..."
  if ! timeout 12 ros2 topic echo "${topic}" --once \
      --qos-reliability best_effort >/dev/null 2>&1; then
    echo "ERROR: ${topic} has a publisher but no readable messages. Recording not started." >&2
    exit 3
  fi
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
  "gt": "gt_trajectory.csv (topic=/odom; timestamp_sec,x_m,y_m,yaw_rad)",
  "lower_lidars": "lidar_scans.bin (left/right; little-endian float32 ranges)",
  "lidar_binary_magic": "FLIFTLS1",
  "lidar_record_header": "sensor_id:u8,timestamp:f64,angle_min:f32,angle_increment:f32,range_min:f32,range_max:f32,scan_time:f32,count:u16; then count float32 ranges; 0=left, 1=right, invalid=NaN",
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
"${BENCH_DIR}/bench.sh" record --binary-output "${OUT}/lidar_scans.bin" \
  --gt-output "${OUT}/gt_trajectory.csv" \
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
read -r gt_count left_count right_count < <(/usr/bin/python3 - "${OUT}/lidar_recording_summary.json" <<'PY'
import json, sys
c=json.load(open(sys.argv[1]))['counts']
print(c['gt'],c['left'],c['right'])
PY
)
frame_count="$(($(wc -l < "${OUT}/camera/frame_timestamps.csv") - 1))"
wheel_count="$(($(wc -l < "${OUT}/camera/wheel_encoder_data.csv") - 1))"
echo "Saved: ${OUT}"
echo "Samples: GT=${gt_count}, left=${left_count}, right=${right_count}, camera=${frame_count}, wheel=${wheel_count}"
if (( gt_count == 0 || left_count == 0 || right_count == 0 || frame_count == 0 || wheel_count == 0 )); then
  echo "ERROR: recording is incomplete; one or more sensor streams had no samples." >&2
  exit 5
fi
exit "${status}"
