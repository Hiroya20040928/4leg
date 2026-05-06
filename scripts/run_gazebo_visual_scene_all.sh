#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

DURATION="${1:-90}"

bash scripts/run_gazebo_visual_scene.sh symmetric "$DURATION" 0.55
bash scripts/run_gazebo_visual_scene.sh always_asymmetric "$DURATION" 0.55
bash scripts/run_gazebo_visual_scene.sh conditional_impulse "$DURATION" 0.55
bash scripts/run_gazebo_visual_scene.sh long_walk "$DURATION" 1.00
