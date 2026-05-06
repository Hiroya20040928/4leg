#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

IMAGE="${A1_NOETIC_IMAGE:-conditional-lateralization-noetic:local}"
TIMEOUT_SECONDS="${A1_ROSLAUNCH_TIMEOUT:-10}"
CONTROLLERS="${A1_STAGE_B_CONTROLLERS:-symmetric always_asymmetric conditional}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
  bash scripts/docker_build_noetic.sh
fi

mkdir -p results/stage_b_full
printf 'timestamp,stage,controller_type,trial_config,trial_status,notes\n' > results/stage_b_full/launch_summary.csv

for controller in $CONTROLLERS; do
  echo "[docker-ros-full] launching controller=${controller}"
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
    -lc "set -e; mkdir -p /tmp/ros_logs /workspace/results/stage_b_full/${controller}; source /opt/ros/noetic/setup.bash; catkin_make; source devel/setup.bash; timeout ${TIMEOUT_SECONDS}s roslaunch a1_lateral_recovery stage_b_gazebo.launch dry_run:=true gui:=true headless:=false controller_type:=${controller} trial_config:=/workspace/ros_ws/src/a1_lateral_recovery/config/stage_b_full.yaml log_dir:=/workspace/results/stage_b_full/${controller} || code=\$?; if [ \"\${code:-0}\" = 124 ]; then echo '[docker-ros-full] roslaunch dry-run timeout reached after startup; treating as success'; exit 0; fi; exit \${code:-0}"
  printf '%s,full,%s,%s,%s,%s\n' "$(date -Is)" "$controller" "stage_b_full.yaml" "dry_run_ready" "simulation-only; no hardware communication" >> results/stage_b_full/launch_summary.csv
done
