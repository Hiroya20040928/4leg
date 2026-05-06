#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"

python3 -m a1_experiments.run_qualified_long_horizon \
  --mode all \
  --baseline-output results/qualified_baseline_1km \
  --disturbance-output results/qualified_disturbance_full \
  --report-output reports/qualified_long_horizon \
  --baseline-repeats 10 \
  --disturbance-repeats 10 \
  --noise-levels none,nominal,high
