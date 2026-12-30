#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Safe Isolated Conda/Mamba RoboStack ROS 1 Noetic Setup for Ubuntu 22.04 / 24.04 / 26.04
# Never touches host ROS 2 Humble / Jazzy / Kilted / Rolling!
set -e
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
ENV_NAME="${ROS1_CONDA_ENV:-hexapod_ros1}"

if command -v mamba >/dev/null 2>&1; then
  PM="mamba"
elif command -v conda >/dev/null 2>&1; then
  PM="conda"
else
  echo "ERROR: Install Miniconda/Anaconda/Mambaforge first, then re-run this script."
  exit 1
fi

echo "[setup_conda_noetic] Creating isolated env '$ENV_NAME' (robostack-staging ROS Noetic)..."
"$PM" create -y -n "$ENV_NAME" -c conda-forge -c robostack-staging \
  python=3.11 ros-noetic-desktop ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
  ros-noetic-ros-control ros-noetic-ros-controllers ros-noetic-xacro \
  ros-noetic-joint-state-publisher-gui ros-noetic-teleop-twist-keyboard \
  ros-noetic-slam-toolbox cmake ninja pkg-config

echo "[setup_conda_noetic] Done! Note: if Conda installs tbb 2022 alongside gazebo 11.15.1,"
echo "  see README.md Module 5 (TBB 2021 ABI compat headers) for building gazebo_ros_pkgs."
echo "Next: bash scripts/launch_rviz.sh"
