#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

IMAGE="${A1_NOETIC_IMAGE:-conditional-lateralization-noetic:local}"
SCENARIO="${A1_GAZEBO_SCENE:-${1:-conditional_impulse}}"
DURATION="${A1_GAZEBO_DURATION:-${2:-90}}"
SPEED="${A1_GAZEBO_SPEED:-${3:-0.8}}"
IMPULSE_TIME="${A1_GAZEBO_IMPULSE_TIME:-18}"
TIMEOUT_SECONDS="${A1_GAZEBO_TIMEOUT:-180}"
LOG_DIR="/workspace/results/gazebo_visual_scene/${SCENARIO}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  bash scripts/docker_build_noetic.sh
fi

X11_ARGS=()
if [ -n "${DISPLAY:-}" ] && [ -d /tmp/.X11-unix ]; then
  X11_ARGS=(-e DISPLAY="${DISPLAY}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw)
fi

docker run --rm \
  --entrypoint /bin/bash \
  --network host \
  --user "$(id -u):$(id -g)" \
  -e HOME=/tmp \
  -e ROS_LOG_DIR=/tmp/ros_logs \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  "${X11_ARGS[@]}" \
  -v "$ROOT":/workspace \
  -w /workspace/ros_ws \
  "$IMAGE" \
  -lc "set -e; mkdir -p /tmp/ros_logs ${LOG_DIR}; source /opt/ros/noetic/setup.bash; catkin_make; source devel/setup.bash; timeout ${TIMEOUT_SECONDS}s roslaunch a1_lateral_recovery gazebo_visual_scene.launch gui:=true headless:=false scenario:=${SCENARIO} scene_duration:=${DURATION} scene_speed:=${SPEED} impulse_time:=${IMPULSE_TIME} log_dir:=${LOG_DIR} || code=\$?; if [ \"\${code:-0}\" = 124 ]; then echo '[docker-ros-gazebo-visual] timeout reached; scene may still be startup-limited'; exit 124; fi; exit \${code:-0}"
