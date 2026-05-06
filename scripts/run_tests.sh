#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export PYTHONPATH="$ROOT/python:$ROOT/sim_pybullet:${PYTHONPATH:-}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1

if python3 -m pytest --version >/dev/null 2>&1; then
  python3 -m pytest -q python/tests
else
  echo "[tests] pytest not available; running unittest discovery"
  python3 -m unittest discover -s python/tests -p 'test_*.py'
fi
