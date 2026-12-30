#!/usr/bin/env bash
# Universal Auto-Setup: detects Ubuntu 18.04 / 20.04 / 22.04 / 24.04 / 26.04
# and configures the matching ROS 1 / ROS 2 workspace + MuJoCo RL venv cleanly!
set -e
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UBU_VER="$(. /etc/os-release && echo "${VERSION_ID:-unknown}")"
UBU_NAME="$(. /etc/os-release && echo "${VERSION_CODENAME:-unknown}")"

echo "================================================================"
echo " HEXAPOD_SIMULATION_SICK_SLAM — Universal Auto-Setup"
echo " Detected OS: Ubuntu $UBU_VER ($UBU_NAME)"
echo "================================================================"

case "$UBU_VER" in
  18.04*)
    ROS_DISTRO_TARGET="melodic"
    echo "[auto] Target: ROS 1 Melodic + Gazebo 9 + RViz"
    echo "[auto] Install system deps (if missing): sudo apt install ros-melodic-desktop-full ros-melodic-ros-control ros-melodic-ros-controllers ros-melodic-gazebo-ros-control ros-melodic-joint-state-publisher-gui ros-melodic-xacro ros-melodic-slam-toolbox"
    if [ -f /opt/ros/melodic/setup.bash ]; then
      source /opt/ros/melodic/setup.bash
      (cd "$REPO_ROOT/ros1_ws" && catkin_make)
    fi
    ;;
  20.04*)
    ROS_DISTRO_TARGET="noetic"
    echo "[auto] Target: ROS 1 Noetic + Gazebo 11 + RViz"
    echo "[auto] Install system deps (if missing): sudo apt install ros-noetic-desktop-full ros-noetic-ros-control ros-noetic-ros-controllers ros-noetic-gazebo-ros-control ros-noetic-joint-state-publisher-gui ros-noetic-xacro ros-noetic-slam-toolbox"
    if [ -f /opt/ros/noetic/setup.bash ]; then
      source /opt/ros/noetic/setup.bash
      (cd "$REPO_ROOT/ros1_ws" && catkin_make)
    fi
    ;;
  22.04*)
    ROS_DISTRO_TARGET="humble"
    echo "[auto] Target: ROS 2 Humble + Gazebo Fortress (ros_gz) + RViz2 + SLAM Toolbox"
    bash "$REPO_ROOT/scripts/setup_ros2_meshes.sh"
    if [ -f /opt/ros/humble/setup.bash ]; then
      source /opt/ros/humble/setup.bash
      (cd "$REPO_ROOT/ros2_ws" && colcon build --symlink-install)
    fi
    ;;
  24.04*)
    ROS_DISTRO_TARGET="jazzy"
    echo "[auto] Target: ROS 2 Jazzy + Gazebo Harmonic (ros_gz) + RViz2 + SLAM Toolbox"
    bash "$REPO_ROOT/scripts/setup_ros2_meshes.sh"
    if [ -f /opt/ros/jazzy/setup.bash ]; then
      source /opt/ros/jazzy/setup.bash
      (cd "$REPO_ROOT/ros2_ws" && colcon build --symlink-install)
    fi
    ;;
  26.04*|25.*|26.*)
    echo "[auto] Target: ROS 2 (Kilted / Lyrical / Rolling) + Modern Gazebo (ros_gz) + RViz2"
    bash "$REPO_ROOT/scripts/setup_ros2_meshes.sh"
    for d in kilted lyrical rolling jazzy; do
      if [ -f "/opt/ros/$d/setup.bash" ]; then
        source "/opt/ros/$d/setup.bash"
        (cd "$REPO_ROOT/ros2_ws" && colcon build --symlink-install)
        break
      fi
    done
    ;;
  *)
    echo "[auto] Unrecognized Ubuntu '$UBU_VER' — linking ROS 2 meshes and using Docker or MuJoCo venv."
    bash "$REPO_ROOT/scripts/setup_ros2_meshes.sh"
    ;;
esac

echo "[auto] Setting up isolated MuJoCo RL environment..."
bash "$REPO_ROOT/scripts/setup_mujoco_venv.sh"

echo ""
echo "[auto] COMPLETE! Quick launchers:"
echo "  bash scripts/launch_rviz.sh     # RViz / RViz2"
echo "  bash scripts/launch_gazebo.sh   # Gazebo Classic / Modern Gazebo"
echo "  bash scripts/launch_slam.sh     # SICK SLAM Arena + SLAM Toolbox"
echo "  bash scripts/launch_mujoco.sh   # MuJoCo Physics + IMU-Stabilized Showcase"
echo "  bash scripts/launch_isaac.sh    # NVIDIA Isaac Sim (4.x / 5.x / 2026)"
