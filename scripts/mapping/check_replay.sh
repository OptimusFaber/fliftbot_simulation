#!/usr/bin/env bash
# Verify a recorded run is ready for automatic path replay.
#
#   ./check_replay.sh "$ROS_DATA_ROOT/recordings/sim/DATE/SCENE_LIDAR_run_TIME"
#   ./check_replay.sh "$ROS_DATA_ROOT/recordings/sim/DATE/SCENE_LIDAR_run_TIME/drive_path.jsonl"
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
TARGET="${1:?usage: $0 <run_dir|drive_path.jsonl>}"

if [[ -d "${TARGET}" ]]; then
  PATH_FILE="${TARGET}/drive_path.jsonl"
  RUN_DIR="${TARGET}"
elif [[ -f "${TARGET}" ]]; then
  PATH_FILE="${TARGET}"
  RUN_DIR="$(dirname "${TARGET}")"
else
  echo "ERROR: not found: ${TARGET}"
  exit 1
fi

echo "Checking replay readiness"
echo "  path: ${PATH_FILE}"
echo ""

ok=1

if [[ ! -f "${PATH_FILE}" ]]; then
  echo "[FAIL] drive_path.jsonl missing"
  echo "       Record with: ./scripts/mapping/drive_and_map.sh   +   ./scripts/simulator/teleop.sh"
  exit 1
fi

python3 - "${PATH_FILE}" <<'PY'
import json, math, sys
from pathlib import Path
path = Path(sys.argv[1])
rows = []
for i, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
    line = line.strip()
    if not line:
        continue
    try:
        r = json.loads(line)
    except json.JSONDecodeError as e:
        print(f'[FAIL] line {i}: invalid JSON ({e})')
        sys.exit(1)
    for k in ('t', 'x', 'y', 'yaw'):
        if k not in r:
            print(f'[FAIL] line {i}: missing key {k}')
            sys.exit(1)
    rows.append(r)

n = len(rows)
print(f'[OK]   samples: {n}')
if n < 2:
    print('[FAIL] need ≥2 waypoints for replay')
    sys.exit(1)

span = math.hypot(rows[-1]['x'] - rows[0]['x'], rows[-1]['y'] - rows[0]['y'])
yaw_span = abs(math.atan2(
    math.sin(rows[-1]['yaw'] - rows[0]['yaw']),
    math.cos(rows[-1]['yaw'] - rows[0]['yaw'])))
print(f'[OK]   start: ({rows[0]["x"]:.3f}, {rows[0]["y"]:.3f}, yaw={rows[0]["yaw"]:.3f})')
print(f'[OK]   end:   ({rows[-1]["x"]:.3f}, {rows[-1]["y"]:.3f}, yaw={rows[-1]["yaw"]:.3f})')
print(f'[OK]   span:  {span:.3f} m, Δyaw={math.degrees(yaw_span):.1f}°')
if span < 0.2 and yaw_span < 0.2:
    print('[WARN] path almost stationary — replay will finish immediately')
print('[OK]   format compatible with ./scripts/mapping/replay_path.sh')
PY

META="${RUN_DIR}/drive_path.meta.json"
if [[ -f "${META}" ]]; then
  echo "[OK]   meta: ${META}"
else
  echo "[WARN] drive_path.meta.json missing (ok if recorded with older logger)"
fi

ENC="${RUN_DIR}/encoder.jsonl"
if [[ -f "${ENC}" ]]; then
  enc_n=$(wc -l < "${ENC}" | tr -d ' ')
  echo "[OK]   encoder.jsonl lines: ${enc_n} (for mapping, not required for path replay)"
else
  echo "[WARN] encoder.jsonl missing (mapping sew may lack wheel odom)"
fi

npz_n=$(find "${RUN_DIR}/horizon" -maxdepth 1 -name '[0-9][0-9][0-9][0-9][0-9]_*.npz' 2>/dev/null | wc -l | tr -d ' ')
json_n=$(find "${RUN_DIR}" -maxdepth 1 -name '[0-9][0-9][0-9][0-9][0-9]_*.json' 2>/dev/null | wc -l | tr -d ' ')
echo "[INFO] lidar horizon npz: ${npz_n}   frame json: ${json_n}"

echo ""
echo "Replay:"
echo "  1. ./scripts/simulator/gazebo.sh"
echo "  2. ./scripts/simulator/build.sh"
echo "  3. Place robot near path start (see start pose above)"
echo "  4. ./scripts/mapping/replay_path.sh ${PATH_FILE}"
