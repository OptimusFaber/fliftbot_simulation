#!/usr/bin/env bash
# Launch the small loader test polygon (saved copy of loader_polygon).
set -eo pipefail
export PYTHONNOUSERSITE=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
exec "${ROOT}/scripts/simulator/gazebo.sh" test_polygon
