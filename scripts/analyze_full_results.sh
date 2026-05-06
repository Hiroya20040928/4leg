#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"

python3 -m a1_analysis.make_report \
  --input results/stage_a_full/trials.jsonl \
  --output reports/full_report \
  --label full

