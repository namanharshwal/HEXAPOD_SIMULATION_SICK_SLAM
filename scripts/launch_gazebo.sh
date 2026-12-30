#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Auto-launches Gazebo Classic (ROS 1) or Modern Gazebo (ROS 2) cleanly with conflict isolation!
# Usage: bash scripts/launch_gazebo.sh [auto|ros1|ros2] [extra args...]
set -e
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MODE="${1:-auto}"
if [ "$MODE" = "auto" ] || [ "$MODE" = "ros1" ] || [ "$MODE" = "ros2" ]; then
  shift 2>/dev/null || true
else
  MODE="auto"
fi

if [ "$MODE" = "ros1" ] || { [ "$MODE" = "auto" ] && [ -f "$REPO_ROOT/ros1_ws/devel/setup.bash" ]; }; then
  # shellcheck disable=SC1091
  source "$REPO_ROOT/scripts/env_isolate.sh" ros1
  exec roslaunch hexapod_sim_launch hexapod_full_sim.launch "$@"
fi

if [ -f "$REPO_ROOT/ros2_ws/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$REPO_ROOT/scripts/env_isolate.sh" ros2
  exec ros2 launch hexapod_ros2_description gazebo_sim.launch.py "$@"
fi

echo "No built workspace found yet. Run: bash scripts/setup_auto.sh"
echo "Or use Docker: docker compose -f docker/docker-compose.yml run --rm jazzy"
exit 1
