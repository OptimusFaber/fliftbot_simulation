#!/usr/bin/env bash
# Build the standalone simulator; mapping is an optional external pipeline.
set -eo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS_ROOT="$(cd "${ROOT}/.." && pwd)"
cd "${WS_ROOT}"

# ~/.local setuptools 83.x is incompatible with system packaging 21.x and
# breaks `colcon build` with:
#   TypeError: canonicalize_version() ... strip_trailing_zero
export PYTHONNOUSERSITE=1

set +u
source /opt/ros/humble/setup.bash
colcon build \
  --base-paths "${ROOT}" \
  --packages-select fliftbot_sim \
  --symlink-install "$@"
