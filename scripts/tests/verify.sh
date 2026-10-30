#!/usr/bin/env bash
set -euo pipefail
export PYTHONNOUSERSITE=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
cd "${ROOT}"
/usr/bin/python3 scripts/tests/verify_repository.py
PYTHONPATH="${ROOT}/src${PYTHONPATH:+:${PYTHONPATH}}" /usr/bin/python3 -m pytest tests -q "$@"
