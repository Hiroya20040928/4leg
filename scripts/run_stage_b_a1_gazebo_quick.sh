#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

UPSTREAM_URDF="ros_ws/src/a1_description/urdf/a1.urdf"
SIM_URDF="ros_ws/src/a1_description/urdf/a1_sim_no_plugins.urdf"

if [ ! -f "$UPSTREAM_URDF" ]; then
  {
    echo ""
    echo "## $(date -Is) Stage B A1 Gazebo quick unavailable"
    echo ""
    echo "- Missing vendored A1 URDF: \`$UPSTREAM_URDF\`."
    echo "- Human action: fetch/copy Unitree \`a1_description\` into \`ros_ws/src/a1_description\`."
  } >> BLOCKERS.md
  echo "[stage-b-a1] Missing A1 URDF; recorded in BLOCKERS.md"
  exit 0
fi

python3 scripts/make_a1_sim_urdf.py --input "$UPSTREAM_URDF" --output "$SIM_URDF"

if command -v docker >/dev/null 2>&1; then
  bash scripts/docker_ros_a1_gazebo_quick.sh
  exit 0
fi

if [ ! -f /opt/ros/noetic/setup.bash ] || ! command -v roslaunch >/dev/null 2>&1; then
  {
    echo ""
    echo "## $(date -Is) Stage B A1 Gazebo quick unavailable"
    echo ""
    echo "- Docker and host ROS Noetic were unavailable."
    echo "- Verification command: \`source /opt/ros/noetic/setup.bash && roslaunch a1_lateral_recovery stage_b_a1_gazebo_quick.launch dry_run:=true gui:=true\`"
  } >> BLOCKERS.md
  echo "[stage-b-a1] ROS Noetic unavailable; recorded in BLOCKERS.md"
  exit 0
fi

source /opt/ros/noetic/setup.bash
if [ -f ros_ws/devel/setup.bash ]; then
  source ros_ws/devel/setup.bash
fi

roslaunch a1_lateral_recovery stage_b_a1_gazebo_quick.launch dry_run:=true gui:=true headless:=false
