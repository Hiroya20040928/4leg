#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"
export A1_FULL_ORDER_GUI="${A1_FULL_ORDER_GUI:-1}"

python3 sim_pybullet/run_full_order_validation.py \
  --output results/stage_a_full_order_validation \
  --gui "$A1_FULL_ORDER_GUI"
