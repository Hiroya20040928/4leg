#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

SCENARIO="${1:-conditional_impulse}"
DURATION="${2:-90}"
SPEED="${3:-0.8}"
UPSTREAM_URDF="ros_ws/src/a1_description/urdf/a1.urdf"
SIM_URDF="ros_ws/src/a1_description/urdf/a1_sim_no_plugins.urdf"

if [ ! -f "$UPSTREAM_URDF" ]; then
  echo "[gazebo-visual] Missing A1 URDF: $UPSTREAM_URDF" >&2
  exit 1
fi

python3 scripts/make_a1_sim_urdf.py --input "$UPSTREAM_URDF" --output "$SIM_URDF"

if command -v docker >/dev/null 2>&1; then
  A1_GAZEBO_SCENE="$SCENARIO" A1_GAZEBO_DURATION="$DURATION" A1_GAZEBO_SPEED="$SPEED" \
    bash scripts/docker_ros_gazebo_visual_scene.sh "$SCENARIO" "$DURATION" "$SPEED"
  exit 0
fi

if [ ! -f /opt/ros/noetic/setup.bash ] || ! command -v roslaunch >/dev/null 2>&1; then
  echo "[gazebo-visual] Docker and host ROS Noetic were unavailable." >&2
  exit 1
fi

source /opt/ros/noetic/setup.bash
if [ -f ros_ws/devel/setup.bash ]; then
  source ros_ws/devel/setup.bash
fi

mkdir -p "results/gazebo_visual_scene/${SCENARIO}"
roslaunch a1_lateral_recovery gazebo_visual_scene.launch \
  gui:=true \
  headless:=false \
  scenario:="$SCENARIO" \
  scene_duration:="$DURATION" \
  scene_speed:="$SPEED" \
  log_dir:="$(pwd)/results/gazebo_visual_scene/${SCENARIO}"
