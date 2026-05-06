#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"
export A1_SHOW_GUI="${A1_SHOW_GUI:-1}"

python3 -m a1_analysis.make_report \
  --input results/stage_a_quick/trials.jsonl \
  --output reports/quick_report \
  --label quick

