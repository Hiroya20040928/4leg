#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"

python3 -m a1_experiments.run_qualified_long_horizon \
  --mode baseline \
  --baseline-output results/qualified_baseline_1km \
  --baseline-repeats 10
