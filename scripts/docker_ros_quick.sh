#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

IMAGE="${A1_NOETIC_IMAGE:-conditional-lateralization-noetic:local}"
TIMEOUT_SECONDS="${A1_ROSLAUNCH_TIMEOUT:-8}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  bash scripts/docker_build_noetic.sh
fi

docker run --rm \
  --entrypoint /bin/bash \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp \
  -e ROS_LOG_DIR=/tmp/ros_logs \
  -e DISPLAY="${DISPLAY:-}" \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$ROOT":/workspace \
  -w /workspace/ros_ws \
  "$IMAGE" \
  -lc "set -e; mkdir -p /tmp/ros_logs /workspace/results/stage_b_quick; source /opt/ros/noetic/setup.bash; catkin_make; source devel/setup.bash; timeout ${TIMEOUT_SECONDS}s roslaunch a1_lateral_recovery stage_b_gazebo_quick.launch dry_run:=true gui:=true headless:=false log_dir:=/workspace/results/stage_b_quick || code=\$?; if [ \"\${code:-0}\" = 124 ]; then echo '[docker-ros] roslaunch dry-run timeout reached after startup; treating as success'; exit 0; fi; exit \${code:-0}"
