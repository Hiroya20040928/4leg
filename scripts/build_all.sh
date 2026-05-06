#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

echo "[build] Python syntax check"
python3 -m compileall -q python sim_pybullet

echo "[build] ROS/Gazebo package check"
if command -v catkin >/dev/null 2>&1 && [ -f /opt/ros/noetic/setup.bash ]; then
  (
    cd ros_ws
    source /opt/ros/noetic/setup.bash
    catkin build
  )
elif command -v docker >/dev/null 2>&1; then
  echo "[build] Host ROS Noetic unavailable; trying Docker Noetic build"
  if bash scripts/docker_ros_build.sh; then
    echo "[build] ROS workspace built in Docker Noetic"
  else
    {
      echo ""
      echo "## $(date -Is) build_all Docker ROS build failed"
      echo ""
      echo "- Host ROS Noetic was unavailable and Docker Noetic build failed."
      echo "- Command to reproduce: \`bash scripts/docker_ros_build.sh\`"
    } >> BLOCKERS.md
    exit 1
  fi
else
  {
    echo ""
    echo "## $(date -Is) build_all ROS skip"
    echo ""
    echo "- catkin_tools or ROS Noetic was not found, so ROS workspace build was skipped."
    echo "- Command to verify: \`source /opt/ros/noetic/setup.bash && catkin --version && cd ros_ws && catkin build\`"
  } >> BLOCKERS.md
  echo "[build] ROS build skipped and recorded in BLOCKERS.md"
fi

echo "[build] completed"
