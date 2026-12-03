#!/usr/bin/env bash
# Replay every existing benchmark estimator over the same saved route.
set -euo pipefail
export PYTHONNOUSERSITE=1
BENCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN="${1:?usage: compare_all.sh lidar_scans.bin|run.jsonl [OUTPUT_DIR]}"
OUT="${2:-$(dirname "${RUN}")/report}"
"${BENCH_DIR}/bench.sh" compare "${RUN}" --output "${OUT}"
for variant in prediction refine combined stable_map; do
  /usr/bin/python3 "${BENCH_DIR}/rough_ablation.py" "${RUN}" \
    --variant "${variant}" --output "${OUT}"
done
echo "All comparisons: ${OUT}"
