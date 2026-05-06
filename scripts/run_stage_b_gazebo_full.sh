#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

if [ ! -f /opt/ros/noetic/setup.bash ] || ! command -v roslaunch >/dev/null 2>&1; then
  if command -v docker >/dev/null 2>&1; then
    echo "[stage-b-full] Host ROS Noetic unavailable; trying Docker Noetic full dry-run"
    bash scripts/docker_ros_full.sh
    {
      echo ""
      echo "## $(date -Is) Stage B Gazebo full dry-run via Docker"
      echo ""
      echo "- Host ROS Noetic was unavailable."
      echo "- Docker image \`conditional-lateralization-noetic:local\` was used for full-config ROS Noetic dry-run."
      echo "- Controllers launched in dry-run: symmetric, always_asymmetric, conditional."
      echo "- Launch was dry-run only and did not start hardware communication."
    } >> RUN_LOG.md
    exit 0
  fi
  {
    echo ""
    echo "## $(date -Is) Stage B Gazebo full dry-run unavailable"
    echo ""
    echo "- ROS Noetic or roslaunch is not available in this environment."
    echo "- Docker was unavailable."
    echo "- Verification command: \`source /opt/ros/noetic/setup.bash && roslaunch a1_lateral_recovery stage_b_gazebo.launch dry_run:=true trial_config:=\$(pwd)/ros_ws/src/a1_lateral_recovery/config/stage_b_full.yaml\`"
  } >> BLOCKERS.md
  echo "[stage-b-full] ROS Noetic unavailable; recorded in BLOCKERS.md"
  exit 0
fi

source /opt/ros/noetic/setup.bash
if [ -f ros_ws/devel/setup.bash ]; then
  source ros_ws/devel/setup.bash
fi

mkdir -p results/stage_b_full
printf 'timestamp,stage,controller_type,trial_config,trial_status,notes\n' > results/stage_b_full/launch_summary.csv
for controller in symmetric always_asymmetric conditional; do
  roslaunch a1_lateral_recovery stage_b_gazebo.launch \
    dry_run:=true \
    gui:=true \
    headless:=false \
    controller_type:="$controller" \
    trial_config:="$ROOT/ros_ws/src/a1_lateral_recovery/config/stage_b_full.yaml" \
    log_dir:="$ROOT/results/stage_b_full/$controller"
  printf '%s,full,%s,%s,%s,%s\n' "$(date -Is)" "$controller" "stage_b_full.yaml" "dry_run_ready" "simulation-only; no hardware communication" >> results/stage_b_full/launch_summary.csv
done
