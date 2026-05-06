#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:${PYTHONPATH:-}"

python3 -m a1_analysis.full_order_validation_report \
  --input results/stage_a_full_order_validation/trials.csv \
  --output reports/full_order_validation
