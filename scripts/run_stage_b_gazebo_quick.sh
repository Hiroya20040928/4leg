#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [ ! -f /opt/ros/noetic/setup.bash ] || ! command -v roslaunch >/dev/null 2>&1; then
  if command -v docker >/dev/null 2>&1; then
    echo "[stage-b] Host ROS Noetic unavailable; trying Docker Noetic dry-run"
    if bash scripts/docker_ros_quick.sh; then
      {
        echo ""
        echo "## $(date -Is) Stage B Gazebo quick via Docker"
        echo ""
        echo "- Host ROS Noetic was unavailable."
        echo "- Docker image \`conditional-lateralization-noetic:local\` was used for ROS Noetic dry-run."
        echo "- Launch was dry-run only and did not start hardware communication."
      } >> RUN_LOG.md
      exit 0
    fi
  fi
  {
    echo ""
    echo "## $(date -Is) Stage B Gazebo quick unavailable"
    echo ""
    echo "- ROS Noetic or roslaunch is not available in this environment."
    echo "- No Gazebo/ROS quick experiment was run."
    echo "- Verification command: \`source /opt/ros/noetic/setup.bash && roslaunch a1_lateral_recovery stage_b_gazebo_quick.launch dry_run:=true\`"
  } >> BLOCKERS.md
  echo "[stage-b] ROS Noetic unavailable; recorded in BLOCKERS.md"
  exit 0
fi

source /opt/ros/noetic/setup.bash
if [ -f ros_ws/devel/setup.bash ]; then
  source ros_ws/devel/setup.bash
fi

roslaunch a1_lateral_recovery stage_b_gazebo_quick.launch dry_run:=true gui:=true headless:=false
