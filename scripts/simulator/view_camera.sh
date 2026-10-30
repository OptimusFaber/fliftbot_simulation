#!/usr/bin/env bash
# Alias for ./fliftbot_simulation/scripts/simulator/view_cameras.sh
exec "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/view_cameras.sh" "$@"
