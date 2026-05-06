#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

rm -f results/stage_a_quick/trials.csv results/stage_a_quick/trials.jsonl
rm -f reports/quick_report/*.csv reports/quick_report/quick_report.md
rm -rf reports/quick_report/figures

echo "[clean] Removed generated quick outputs only."

