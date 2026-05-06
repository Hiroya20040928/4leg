#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

IMAGE="${A1_NOETIC_IMAGE:-conditional-lateralization-noetic:local}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  bash scripts/docker_build_noetic.sh
fi

docker run --rm \
  --entrypoint /bin/bash \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp \
  -v "$ROOT":/workspace \
  -w /workspace/ros_ws \
  "$IMAGE" \
  -lc "set -e; source /opt/ros/noetic/setup.bash; catkin_make"
