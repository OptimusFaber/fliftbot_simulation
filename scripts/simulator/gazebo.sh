#!/usr/bin/env bash
# Launch Ignition Gazebo. Pick a world and the upper lidar (lower lidars stay 4A/4B).
#
# Interactive (TTY, no args):
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh
#
# Non-interactive:
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh warehouse
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh room pandar
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh --map warehouse --lidar 2d --lidar-rate 20 --odom-rate 20
set -eo pipefail
export PYTHONNOUSERSITE=1

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

MAPS=(warehouse room bs tver_agro test_polygon)
EXPERIMENTS=(loader_polygon wheel_calibration)
LIDARS=(2d dephan pandar)

usage() {
  cat <<EOF
Usage: ./fliftbot_simulation/scripts/simulator/gazebo.sh [map] [lidar]
       ./fliftbot_simulation/scripts/simulator/gazebo.sh --map MAP --lidar LIDAR [--lidar-rate 10|20|25] [--odom-rate 10|20]

Maps / карты:
  warehouse        OpenRobotics склад (default)
  room             измеренная комната GT
  bs               исправленная карта BS с метками
  tver_agro        Тверь-Агро, карта по плану и видео
  test_polygon     тестовый полигон

Experimental worlds / экспериментальные миры:
  loader_polygon
  wheel_calibration  пустая плоскость для проверки колёсной модели

Upper lidar / верхний лидар (нижние 4A/4B не меняются):
  2d               текущий Ø5×3 см, 360°, 12 м (default)
  dephan           DePHAN M360, 2300 points, 360°, 150 м, 10/20/25 Hz
  pandar           Pandar40P, 40 ch, −25°…+15°, 0.3–200 м

Examples:
  ./fliftbot_simulation/scripts/simulator/gazebo.sh
  ./fliftbot_simulation/scripts/simulator/gazebo.sh warehouse pandar
  ./fliftbot_simulation/scripts/simulator/gazebo.sh --map room --lidar 2d --lidar-rate 20 --odom-rate 20
EOF
}

normalize_map() {
  local v="${1%.sdf}"
  v="${v##*/}"
  [[ "${v}" == "real_room" ]] && v="room"
  printf '%s' "${v}"
}

normalize_lidar() {
  local v="${1,,}"
  case "${v}" in
    2d|current|up|small) printf '2d' ;;
    dephan|dephan_m360|m360) printf 'dephan' ;;
    pandar|pandar40|pandar40p|hesai) printf 'pandar' ;;
    *) printf '%s' "${v}" ;;
  esac
}

MAP=""
LIDAR=""
LIDAR_RATE="${LIDAR_RATE:-10}"
ODOM_RATE="${ODOM_RATE:-20}"
HEADLESS=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --headless) HEADLESS=1; shift ;;
    --map|--lidar|--lidar-rate|--odom-rate)
      if [[ $# -lt 2 || "$2" == --* ]]; then
        echo "Missing value for $1" >&2
        exit 2
      fi
      case "$1" in
        --map) MAP="$(normalize_map "$2")" ;;
        --lidar) LIDAR="$(normalize_lidar "$2")" ;;
        --lidar-rate) LIDAR_RATE="$2" ;;
        --odom-rate) ODOM_RATE="$2" ;;
      esac
      shift 2 ;;
    warehouse|warehouse.sdf|bs|bs.sdf|room|room.sdf|real_room|real_room.sdf|tver_agro|tver_agro.sdf|test_polygon|test_polygon.sdf|loader_polygon|loader_polygon.sdf|wheel_calibration|wheel_calibration.sdf)
      MAP="$(normalize_map "$1")"; shift ;;
    2d|dephan|dephan_m360|m360|pandar|pandar40|pandar40p|hesai|current|up|small)
      LIDAR="$(normalize_lidar "$1")"; shift ;;
    *.sdf)
      MAP="$(normalize_map "$1")"; shift ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

pick() {
  local prompt="$1"
  shift
  local options=("$@")
  local i choice
  echo "${prompt}" >&2
  for i in "${!options[@]}"; do
    printf "  [%d] %s\n" "$((i + 1))" "${options[$i]}" >&2
  done
  read -r -p "> " choice || true
  if [[ -z "${choice}" ]]; then
    printf '%s' "${options[0]}"
    return
  fi
  if [[ "${choice}" =~ ^[0-9]+$ ]] && (( choice >= 1 && choice <= ${#options[@]} )); then
    printf '%s' "${options[$((choice - 1))]}"
    return
  fi
  printf '%s' "$(normalize_map "$(normalize_lidar "${choice}")")"
}

if [[ -z "${MAP}" || -z "${LIDAR}" ]]; then
  if [[ -t 0 ]]; then
    echo "=== Gazebo launch ==="
    if [[ -z "${MAP}" ]]; then
      MAP="$(pick "Карта / Map:" "${MAPS[@]}")"
    fi
    if [[ -z "${LIDAR}" ]]; then
      LIDAR="$(pick "Верхний лидар / Upper lidar:" \
        "2d  (Ø5×3 см, 360°, 12 м)" \
        "dephan  (M360, 2300 points, 150 м)" \
        "pandar  (Pandar40P, 40 ch, 200 м)")"
      case "${LIDAR}" in
        dephan*) LIDAR=dephan ;;
        pandar*) LIDAR=pandar ;;
        *) LIDAR=2d ;;
      esac
    fi
  else
    MAP="${MAP:-warehouse}"
    LIDAR="${LIDAR:-2d}"
  fi
fi

MAP="$(normalize_map "${MAP}")"
LIDAR="$(normalize_lidar "${LIDAR}")"

valid_map=0
for m in "${MAPS[@]}" "${EXPERIMENTS[@]}"; do
  [[ "${MAP}" == "${m}" ]] && valid_map=1
done
if [[ "${valid_map}" -ne 1 ]]; then
  echo "Unknown map: ${MAP}" >&2
  usage >&2
  exit 1
fi
if [[ "${LIDAR}" != "2d" && "${LIDAR}" != "dephan" && "${LIDAR}" != "pandar" ]]; then
  echo "Unknown lidar: ${LIDAR}" >&2
  usage >&2
  exit 1
fi

DATA_ROOT="${ROS_DATA_ROOT:-$(cd "${ROOT}/.." && pwd)/ros-data}"
mkdir -p "${DATA_ROOT}/.runtime"
if [[ "${LIDAR_RATE}" != "10" && "${LIDAR_RATE}" != "20" && "${LIDAR_RATE}" != "25" ]]; then
  echo "LIDAR_RATE must be 10, 20 or 25 (got ${LIDAR_RATE})" >&2
  exit 1
fi
if [[ "${LIDAR_RATE}" == "25" && "${LIDAR}" != "dephan" ]]; then
  echo "LIDAR_RATE=25 is supported only for DePHAN (got ${LIDAR})" >&2
  exit 1
fi
if [[ "${ODOM_RATE}" != "10" && "${ODOM_RATE}" != "20" ]]; then
  echo "ODOM_RATE must be 10 or 20 (got ${ODOM_RATE})" >&2
  exit 1
fi
printf 'SIM_SCENE=%s\nSIM_LIDAR=%s\nLIDAR_RATE=%s\nODOM_RATE=%s\n' \
  "${MAP}" "${LIDAR}" "${LIDAR_RATE}" "${ODOM_RATE}" \
  > "${DATA_ROOT}/.runtime/simulation.env"

if [[ " ${MAPS[*]} " == *" ${MAP} "* ]]; then
  WORLD_PATH="${ROOT}/simulation/maps/${MAP}/world.sdf"
else
  WORLD_PATH="${ROOT}/simulation/experiments/worlds/${MAP}.sdf"
fi
if [[ ! -f "${WORLD_PATH}" ]]; then
  echo "Missing world file: ${WORLD_PATH}" >&2
  exit 1
fi

/usr/bin/python3 "${ROOT}/scripts/simulator/tools/assemble_flifltbot_lidar.py" "${LIDAR}" --rate "${LIDAR_RATE}"

export IGN_GAZEBO_RESOURCE_PATH="${ROOT}/simulation/models/.runtime:${ROOT}/simulation/models:${ROOT}/simulation/maps:${ROOT}/simulation/experiments/worlds:${IGN_GAZEBO_RESOURCE_PATH:-}"
export GZ_SIM_RESOURCE_PATH="${IGN_GAZEBO_RESOURCE_PATH}"

# Same partition as ./fliftbot_simulation/scripts/simulator/build.sh — otherwise teleop /cmd_vel never reaches Gazebo.
# shellcheck source=scripts/gz_transport.sh
source "${ROOT}/scripts/simulator/gz_transport.sh"

# GNOME Wayland + Qt OpenGL: GzScene3D stays black unless we use X11 (xcb).
if [[ "${XDG_SESSION_TYPE:-}" == "wayland" && -z "${QT_QPA_PLATFORM:-}" ]]; then
  export QT_QPA_PLATFORM=xcb
fi

set +u
source /opt/ros/humble/setup.bash
set -u

echo "Gazebo world: ${WORLD_PATH}"
echo "Upper lidar:  ${LIDAR}   (dock 4A/4B unchanged)"
echo "flifltbot: launch only via this script (needs models/ on IGN_GAZEBO_RESOURCE_PATH)"
GAZEBO_ARGS=(-v 4 -r)
[[ "${HEADLESS}" == 1 ]] && GAZEBO_ARGS+=(-s)
exec ign gazebo "${GAZEBO_ARGS[@]}" "${WORLD_PATH}"
