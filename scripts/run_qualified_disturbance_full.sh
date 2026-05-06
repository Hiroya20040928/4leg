#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"

python3 -m a1_experiments.run_qualified_long_horizon \
  --mode disturbance \
  --disturbance-output results/qualified_disturbance_full \
  --disturbance-repeats 10 \
  --noise-levels none,nominal,high
