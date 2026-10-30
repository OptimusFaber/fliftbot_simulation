#!/usr/bin/env bash
# Place the simulated robot at the first recorded pose before path replay.
set -eo pipefail
export PYTHONNOUSERSITE=1

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PATH_FILE="${1:?usage: reset_to_path_start.sh DRIVE_PATH.jsonl}"

# shellcheck source=scripts/simulator/gz_transport.sh
source "${ROOT}/scripts/simulator/gz_transport.sh"

read -r X Y QZ QW < <(/usr/bin/python3 - "${PATH_FILE}" <<'PY'
import json, math, sys
with open(sys.argv[1], encoding='utf-8') as stream:
    for line in stream:
        if line.strip():
            row = json.loads(line)
            yaw = float(row['yaw'])
            print(float(row['x']), float(row['y']),
                  math.sin(yaw / 2.0), math.cos(yaw / 2.0))
            break
    else:
        raise SystemExit('drive path is empty')
PY
)

SET_POSE_SERVICE="$(ign service -l | sed -n 's#^\(/world/[^/]*/set_pose\)$#\1#p' | head -n 1)"
if [[ -z "${SET_POSE_SERVICE}" ]]; then
  echo "No active Gazebo /world/*/set_pose service" >&2
  exit 1
fi

ign service -s "${SET_POSE_SERVICE}" \
  --reqtype ignition.msgs.Pose \
  --reptype ignition.msgs.Boolean \
  --timeout 2000 \
  --req "name: \"flifltbot\", position: {x: ${X}, y: ${Y}, z: 0.0}, orientation: {z: ${QZ}, w: ${QW}}"

echo "Reset flifltbot to path start: (${X}, ${Y})"
