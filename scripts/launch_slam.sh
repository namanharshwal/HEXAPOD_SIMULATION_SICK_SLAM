#!/usr/bin/env bash
# Launches Gazebo Indoor SLAM Arena + Simulated SICK LiDAR + SLAM Toolbox + RViz/RViz2!
set -e
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MODE="${1:-auto}"
shift 2>/dev/null || true

if [ "$MODE" = "ros1" ] || { [ "$MODE" = "auto" ] && [ -f "$REPO_ROOT/ros1_ws/devel/setup.bash" ]; }; then
  unset ROS_DISTRO ROS_ROOT ROS_PACKAGE_PATH ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
  export ROS_HOME="$REPO_ROOT/.ros" ROS_MASTER_URI="http://127.0.0.1:11311" ROS_IP="127.0.0.1" GAZEBO_MASTER_URI="http://127.0.0.1:11345" GAZEBO_IP="127.0.0.1" IGN_IP="127.0.0.1"
  mkdir -p "$ROS_HOME"
  source "$REPO_ROOT/ros1_ws/devel/setup.bash"
  exec roslaunch hexapod_slam_sim sick_slam_sim.launch "$@"
fi

if [ -f "$REPO_ROOT/ros2_ws/install/setup.bash" ]; then
  source "$REPO_ROOT/ros2_ws/install/setup.bash"
  exec ros2 launch hexapod_ros2_description sick_slam_sim.launch.py "$@"
fi

echo "No built workspace found yet. Run: bash scripts/setup_auto.sh"
exit 1
