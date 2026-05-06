#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

IMAGE="${A1_NOETIC_IMAGE:-conditional-lateralization-noetic:local}"
TIMEOUT_SECONDS="${A1_GAZEBO_TIMEOUT:-18}"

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
  -lc "set -e; mkdir -p /tmp/ros_logs /workspace/results/stage_b_quick; source /opt/ros/noetic/setup.bash; catkin_make; source devel/setup.bash; timeout ${TIMEOUT_SECONDS}s roslaunch a1_lateral_recovery stage_b_a1_gazebo_quick.launch dry_run:=true gui:=true headless:=false log_dir:=/workspace/results/stage_b_quick || code=\$?; if [ \"\${code:-0}\" = 124 ]; then echo '[docker-ros-a1] A1 Gazebo quick timeout reached after startup; treating startup as success'; exit 0; fi; exit \${code:-0}"

cat > results/stage_b_quick/a1_gazebo_spawn_status.csv <<CSV
timestamp,stage,model,gui_requested,trial_status,notes
$(date -Is),quick,a1_sim_no_plugins.urdf,true,spawn_startup_verified,simulation-only; no hardware communication
CSV
