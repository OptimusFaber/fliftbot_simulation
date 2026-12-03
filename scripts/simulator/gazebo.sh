#!/usr/bin/env bash
# Launch Ignition Gazebo with a selectable upper-lidar assembly.
#
# Interactive (TTY, no args):
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh
#
# Non-interactive:
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh warehouse
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh room dephan_stick
#   ./fliftbot_simulation/scripts/simulator/gazebo.sh --map warehouse --lidar none
set -eo pipefail
export PYTHONNOUSERSITE=1

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

MAPS=(warehouse room bs bs_new bs_v21 bs_legacy bs_new_workcell tver_agro test_polygon)
LIDARS=(none dephan_stick rplidar_old rplidar_box pandar)

usage() {
  cat <<EOF
Usage: ./fliftbot_simulation/scripts/simulator/gazebo.sh [map] [lidar]
       ./fliftbot_simulation/scripts/simulator/gazebo.sh --map MAP --lidar CONFIG [--lidar-rate 10|20|25] [--odom-rate 10|20]

Maps / карты:
  warehouse        OpenRobotics склад (default)
  room             измеренная комната GT
  bs               актуальная измеренная карта BS (84 метки)
  bs_new           новая карта BS Hybrid v2 из BS_Hybrid_v2_Gazebo.zip
  bs_v21           V21: намоточный станок и свободный выход (84 метки)
  bs_legacy        прежняя реконструкция BS из видео
  bs_new_workcell  отдельная версия с производственным участком
  tver_agro        Тверь-Агро, карта по плану и видео
  test_polygon     тестовый полигон

Upper assembly / верхняя конфигурация (камера и нижние лидары всегда включены):
  none             без верхнего лидара и его дополнительных деталей
  dephan_stick     M1 + M2 + D1 + DePHAN M360 (10/20/25 Hz)
  rplidar          RPLidar на площадке 19×19 см, четыре ножки над коробкой камер
  rplidar_old      стойки R-up + R-top + RPLidar по центру R-top
  rplidar_box      то же, что rplidar (совместимое старое имя)
  pandar           Pandar40P на верхней рамке (совместимость)

Examples:
  ./fliftbot_simulation/scripts/simulator/gazebo.sh
  ./fliftbot_simulation/scripts/simulator/gazebo.sh warehouse dephan_stick
  ./fliftbot_simulation/scripts/simulator/gazebo.sh --map room --lidar rplidar_old --lidar-rate 20 --odom-rate 20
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
    none|no_top|no_upper|without) printf 'none' ;;
    2d|current|up|small|rplidar_old) printf 'rplidar_old' ;;
    rplidar) printf 'rplidar_box' ;;
    rplidar_box) printf 'rplidar_box' ;;
    dephan|dephan_m360|m360|dephan_stick) printf 'dephan_stick' ;;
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
    warehouse|warehouse.sdf|bs|bs.sdf|bs_new|bs_new.sdf|bs_v21|bs_v21.sdf|bs_legacy|bs_legacy.sdf|bs_new_workcell|bs_new_workcell.sdf|room|room.sdf|real_room|real_room.sdf|tver_agro|tver_agro.sdf|test_polygon|test_polygon.sdf)
      MAP="$(normalize_map "$1")"; shift ;;
    none|no_top|no_upper|without|2d|dephan|dephan_m360|m360|dephan_stick|pandar|pandar40|pandar40p|hesai|current|up|small|rplidar|rplidar_old|rplidar_box)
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
      LIDAR="$(pick "Верхняя конфигурация / Upper assembly:" \
        "none  (без верхнего лидара и дополнительных деталей)" \
        "dephan_stick  (M1 + M2 + D1 + DePHAN M360)" \
        "rplidar  (RPLidar на площадке 19×19 см на четырёх ножках над коробкой)" \
        "rplidar_old  (R-up + R-top + RPLidar по центру)" \
        "rplidar_box  (площадка над коробкой камер)" \
        "pandar  (Pandar40P на верхней рамке)")"
      case "${LIDAR}" in
        dephan*) LIDAR=dephan_stick ;;
        rplidar_old*) LIDAR=rplidar_old ;;
        rplidar\ *) LIDAR=rplidar_box ;;
        rplidar_box*) LIDAR=rplidar_box ;;
        pandar*) LIDAR=pandar ;;
        none*) LIDAR=none ;;
      esac
    fi
  else
    MAP="${MAP:-warehouse}"
    LIDAR="${LIDAR:-rplidar_old}"
  fi
fi

MAP="$(normalize_map "${MAP}")"
LIDAR="$(normalize_lidar "${LIDAR}")"

valid_map=0
for m in "${MAPS[@]}"; do
  [[ "${MAP}" == "${m}" ]] && valid_map=1
done
if [[ "${valid_map}" -ne 1 ]]; then
  echo "Unknown map: ${MAP}" >&2
  usage >&2
  exit 1
fi
if [[ "${LIDAR}" != "none" && "${LIDAR}" != "rplidar_old" && "${LIDAR}" != "rplidar_box" && "${LIDAR}" != "dephan_stick" && "${LIDAR}" != "pandar" ]]; then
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
if [[ "${LIDAR_RATE}" == "25" && "${LIDAR}" != "dephan_stick" ]]; then
  echo "LIDAR_RATE=25 is supported only for dephan_stick (got ${LIDAR})" >&2
  exit 1
fi
if [[ "${ODOM_RATE}" != "10" && "${ODOM_RATE}" != "20" ]]; then
  echo "ODOM_RATE must be 10 or 20 (got ${ODOM_RATE})" >&2
  exit 1
fi
printf 'SIM_SCENE=%s\nSIM_LIDAR=%s\nLIDAR_RATE=%s\nODOM_RATE=%s\n' \
  "${MAP}" "${LIDAR}" "${LIDAR_RATE}" "${ODOM_RATE}" \
  > "${DATA_ROOT}/.runtime/simulation.env"

WORLD_MAP="${MAP}"
WORLD_PATH="${ROOT}/simulation/maps/${WORLD_MAP}/world.sdf"
if [[ ! -f "${WORLD_PATH}" ]]; then
  echo "Missing world file: ${WORLD_PATH}" >&2
  exit 1
fi

/usr/bin/python3 "${ROOT}/scripts/simulator/tools/assemble_flifltbot_lidar.py" "${LIDAR}" --rate "${LIDAR_RATE}"

export IGN_GAZEBO_RESOURCE_PATH="${ROOT}/simulation/models/.runtime:${ROOT}/simulation/models:${ROOT}/simulation/maps:${IGN_GAZEBO_RESOURCE_PATH:-}"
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
echo "Upper config: ${LIDAR}   (cameras and lower lidars always enabled)"
echo "flifltbot: launch only via this script (needs models/ on IGN_GAZEBO_RESOURCE_PATH)"
GAZEBO_ARGS=(-v 4 -r)
[[ "${HEADLESS}" == 1 ]] && GAZEBO_ARGS+=(-s)
# Fortress GPU lidar returns only range_min with the legacy Ogre backend on
# this setup, including both lower scanners. Always render sensors with Ogre2.
if [[ "${SIM_RENDER_ENGINE:-ogre2}" != "ogre2" ]]; then
  echo "GPU LiDAR sensors require ogre2; overriding SIM_RENDER_ENGINE=${SIM_RENDER_ENGINE}."
fi
GAZEBO_ARGS+=(--render-engine-server ogre2)
exec ign gazebo "${GAZEBO_ARGS[@]}" "${WORLD_PATH}"
