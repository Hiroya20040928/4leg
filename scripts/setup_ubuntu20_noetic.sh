#!/usr/bin/env bash
set -euo pipefail

echo "[setup] This script documents the requested Ubuntu 20.04 / ROS Noetic setup."
echo "[setup] Review before running. It may require sudo and network access."

if command -v lsb_release >/dev/null 2>&1; then
  lsb_release -a || true
fi

cat <<'CMDS'

# Ubuntu 20.04 / ROS Noetic reference commands:
sudo apt update
sudo apt install -y \
  build-essential cmake git curl wget gnupg2 lsb-release \
  python3 python3-pip python3-venv \
  python3-rosdep python3-rosinstall \
  python3-rosinstall-generator python3-wstool \

sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
sudo apt install -y \
  ros-noetic-desktop-full ros-noetic-gazebo-ros-pkgs \
  ros-noetic-controller-manager ros-noetic-joint-state-controller \
  ros-noetic-robot-state-publisher ros-noetic-xacro \
  python3-catkin-tools

sudo rosdep init || true
rosdep update

python3 -m pip install --user --upgrade pip
python3 -m pip install --user -r requirements.txt

# Optional Unitree simulation repositories should be cloned only for simulation.
# Do not configure hardware networking or launch real robot bridges in this project.
CMDS

echo "[setup] For this run, no sudo command is executed automatically by this script."
