#!/usr/bin/env bash
# Shared preflight helpers for start_robot.sh / check.sh

if [[ -n "${ROOT:-}" && -f "${ROOT}/scripts/simulator/gz_transport.sh" ]]; then
  # shellcheck source=gz_transport.sh
  source "${ROOT}/scripts/simulator/gz_transport.sh"
fi

_odom_live() {
  local pub
  pub=$(ros2 topic info /odom 2>/dev/null | awk '/Publisher count/ {print $3}')
  [[ "${pub:-0}" -gt 0 ]] || return 1
  timeout 5 ros2 topic echo /odom --once >/dev/null 2>&1
}

_lidar_live() {
  _load_sim_state
  local topic pub
  if [[ "${SIM_LIDAR}" == "none" ]]; then
    for topic in /lidar_left/scan /lidar_right/scan; do
      pub=$(ros2 topic info "${topic}" 2>/dev/null | awk '/Publisher count/ {print $3}')
      [[ "${pub:-0}" -gt 0 ]] || return 1
      timeout 5 ros2 topic echo "${topic}" --once >/dev/null 2>&1 || return 1
    done
    return 0
  fi
  pub=$(ros2 topic info /lidar_top/scan 2>/dev/null | awk '/Publisher count/ {print $3}')
  [[ "${pub:-0}" -gt 0 ]] || return 1
  timeout 5 ros2 topic echo /lidar_top/scan --once >/dev/null 2>&1
}

_gazebo_live() {
  ign topic -l 2>/dev/null | grep -q '/model/flifltbot/odometry'
}

# Canonical data layout:
# ros-data/{recordings|results}/{sim|real}/YYYYMMDD/SCENE_LIDAR_run_HHMMSS
_ros_data_root() {
  if [[ -n "${ROS_DATA_ROOT:-}" ]]; then
    printf '%s\n' "${ROS_DATA_ROOT}"
  else
    printf '%s\n' "$(cd "${ROOT}/.." && pwd)/ros-data"
  fi
}

_load_sim_state() {
  local state_file="$(_ros_data_root)/.runtime/simulation.env"
  if [[ -f "${state_file}" ]]; then
    if [[ -z "${SIM_SCENE:-}" ]]; then
      SIM_SCENE="$(awk -F= '$1 == "SIM_SCENE" {print $2; exit}' "${state_file}")"
    fi
    if [[ -z "${SIM_LIDAR:-}" ]]; then
      SIM_LIDAR="$(awk -F= '$1 == "SIM_LIDAR" {print $2; exit}' "${state_file}")"
    fi
  fi
  SIM_SCENE="${SIM_SCENE:-warehouse}"
  SIM_LIDAR="${SIM_LIDAR:-rplidar_old}"
}

_maps_run_dir() {
  local src="${1:-${MAP_SOURCE:-sim}}"
  _load_sim_state
  local scene="${2:-${SIM_SCENE}}"
  local lidar="${3:-${SIM_LIDAR}}"
  local day hour data_root
  day="$(date +%Y%m%d)"
  hour="$(date +%H%M%S)"
  data_root="$(_ros_data_root)"
  printf '%s\n' "${data_root}/recordings/${src}/${day}/${hour}_${lidar}_${scene}"
}

_results_dir_for_run() {
  local run_dir="$1"
  case "${run_dir}" in
    */recordings/*) printf '%s\n' "${run_dir/\/recordings\//\/results\/}" ;;
    */results/*) printf '%s\n' "${run_dir}" ;;
    *)
      echo "ERROR: run path must be inside $(_ros_data_root)/recordings or /results: ${run_dir}" >&2
      return 2
      ;;
  esac
}

_write_lidar_metadata() {
  local output_dir="$1"
  local lidar="${2:-${SIM_LIDAR:-pandar}}"
  local x y z rate
  rate="${LIDAR_RATE:-10}"
  if [[ -f "$(_ros_data_root)/.runtime/simulation.env" ]]; then
    rate="$(awk -F= '$1 == "LIDAR_RATE" {print $2; exit}' "$(_ros_data_root)/.runtime/simulation.env")"
  fi
  rate="${rate:-10}"
  case "${lidar}" in
    pandar) x=1.015; y=0.0; z=1.673 ;;
    dephan|dephan_stick) x=1.376; y=0.301; z=2.104 ;;
    2d|rplidar_old) x=1.015; y=0.0; z=1.620 ;;
    rplidar|rplidar_box) x=1.1005; y=0.3425; z=1.790 ;;
    none)
      echo "ERROR: no upper lidar selected; top-lidar metadata is not available." >&2
      return 2
      ;;
    *)
      echo "ERROR: unsupported simulated lidar '${lidar}'" >&2
      return 2
      ;;
  esac
  mkdir -p "${output_dir}"
  printf '{\n  "format": "lidar.config.v1",\n  "lidar_type": "%s",\n  "sensor": "%s",\n  "rate_hz": %s,\n  "frame": "rotation_axis",\n  "units": "m",\n  "axis": {"x": "forward", "y": "left", "z": "up"},\n  "position_m": {"x": %s, "y": %s, "z": %s},\n  "orientation_deg": {"roll": 0.0, "pitch": 0.0, "yaw": 0.0}\n}\n' \
    "${lidar}" "${lidar}" "${rate}" "${x}" "${y}" "${z}" > "${output_dir}/lidar.config"
}

_stop_bridges() {
  pkill -f 'gazebo_ros_bridges.launch.py' 2>/dev/null || true
  pkill -f 'ros_gz_bridge/parameter_bridge' 2>/dev/null || true
  sleep 2
}

_bridges_node_count() {
  ros2 node list 2>/dev/null | grep -c '/flifltbot_bridge' || true
}

# Start bridges and wait until /odom flows. Needs ROOT and BRIDGES_LOG set.
_ensure_bridges() {
  if _odom_live; then
    return 0
  fi

  local n
  n=$(_bridges_node_count)

  if [[ "${n}" -gt 1 ]]; then
    echo "Duplicate bridge nodes (${n}) — restarting..."
    _stop_bridges
  elif [[ "${n}" -eq 1 ]]; then
    echo "Bridge running but /odom silent — waiting 10s..."
    for _ in $(seq 1 10); do
      sleep 1
      _odom_live && return 0
    done
    echo "Bridge stuck — restarting..."
    _stop_bridges
  else
    echo "Bridges not running — starting..."
  fi

  mkdir -p "$(dirname "${BRIDGES_LOG}")"
  nohup "${ROOT}/scripts/simulator/bridges.sh" >> "${BRIDGES_LOG}" 2>&1 &

  echo -n "  waiting for /odom"
  for _ in $(seq 1 20); do
    echo -n "."
    sleep 1
    if _odom_live; then
      echo " OK"
      return 0
    fi
  done
  echo " FAIL"
  return 1
}
