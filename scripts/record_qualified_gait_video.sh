#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"

python3 -m a1_experiments.view_qualified_gait \
  --source results/qualified_disturbance_full/trials.csv \
  --controller "${A1_VIEW_CONTROLLER:-conditional}" \
  --speed "${A1_VIEW_SPEED:-1.0}" \
  --friction "${A1_VIEW_FRICTION:-0.8}" \
  --phase "${A1_VIEW_PHASE:-0.75}" \
  --impulse "${A1_VIEW_IMPULSE:-4.0}" \
  --recovered-only \
  --gui 0 \
  --output "${A1_VIEW_OUTPUT:-reports/videos/qualified_gait_conditional_phase075_J4.mp4}"
