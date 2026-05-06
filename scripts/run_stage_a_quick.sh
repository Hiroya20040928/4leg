#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"
export A1_SHOW_GUI="${A1_SHOW_GUI:-1}"

python3 sim_pybullet/run_batch.py \
  --config ros_ws/src/a1_lateral_recovery/config/stage_a_quick.yaml \
  --output results/stage_a_quick \
  --label quick \
  --gui "${A1_SHOW_GUI}"

