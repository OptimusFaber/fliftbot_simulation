#!/usr/bin/env bash
# Keyboard teleop for flifltbot (requires gazebo.sh + bridges.sh).
#
#   i / ,  — start forward / reverse
#   u / o  — stop and select +90 / -90 deg steering
#   j / l  — stop and select +45 / -45 deg steering
#   arrows — change speed or steering
#   w / s  — raise / lower forks
#   t      — toggle forks down / 6 cm up
#   k      — stop while retaining steering
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/../install/setup.bash" 2>/dev/null || true
set -u

if ! ros2 topic info /cmd_vel 2>/dev/null | grep -qE 'Subscription count: [1-9]'; then
  echo "WARN: nothing subscribed to /cmd_vel — run ./fliftbot_simulation/scripts/simulator/bridges.sh in another terminal."
elif ! timeout 2 ros2 topic echo /odom --once >/dev/null 2>&1; then
  echo "WARN: /odom silent — Gazebo is not receiving cmd_vel (robot will not move)."
  echo "  Terminal 1: ./fliftbot_simulation/scripts/simulator/gazebo.sh"
  echo "  Terminal 2: ./fliftbot_simulation/scripts/simulator/bridges.sh   (restart it if Gazebo was started after the bridges)"
fi

if [[ ! -t 0 ]]; then
  echo "ERROR: teleop needs an interactive terminal (TTY)."
  echo "  Run ./fliftbot_simulation/scripts/simulator/teleop.sh directly in a terminal, not via pipe or IDE task without TTY."
  exit 1
fi

echo "Keyboard teleop → /cmd_vel  (wheel speed 0.5 m/s, steering up to ±90°)"
echo ""
echo "  i / ,     движение вилами вперёд / назад"
echo "  u / o     стоя выбрать угол колеса +90° / -90°"
echo "  j / l     стоя выбрать угол колеса +45° / -45°"
echo "  ↑ / ↓     увеличить / уменьшить скорость"
echo "  ← / →     увеличить / уменьшить угол на 1°"
echo "  k         остановиться, сохранив угол"
echo "  r         остановиться и сбросить угол"
echo "  f         сбросить угол, сохранив движение"
echo "  w / s     поднять / опустить вилы на 1 см"
echo "  t         переключить вилы вниз / вверх на 6 см"
echo "  Ctrl+C    выход"
echo "  Удерживать клавиши не нужно."
echo ""

exec ros2 run fliftbot_sim teleop_keyboard --ros-args \
  -p use_sim_time:=false \
  -p speed:=0.5 \
  -p turn:=1.5707963267948966
