#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Universal Auto-Setup: detects Ubuntu 18.04 / 20.04 / 22.04 / 24.04 / 26.04 / 26.10 / 27.x
# and configures the matching ROS 1 / ROS 2 workspace + isolated MuJoCo RL venv cleanly.
#
# Usage:
#   bash scripts/setup_auto.sh                  # build detected ROS workspace + MuJoCo venv
#   bash scripts/setup_auto.sh --install-deps   # also run sudo apt-get install for missing ROS deps
#   bash scripts/setup_auto.sh --check-only     # audit OS, conflicts, Docker, Conda, MATLAB, Isaac Sim
#   bash scripts/setup_auto.sh --skip-mujoco    # skip MuJoCo Python venv setup
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
UBU_VER="$(. /etc/os-release && echo "${VERSION_ID:-unknown}")"
UBU_NAME="$(. /etc/os-release && echo "${VERSION_CODENAME:-unknown}")"

INSTALL_DEPS=0
CHECK_ONLY=0
SKIP_MUJOCO=0

for arg in "$@"; do
  case "$arg" in
    --install-deps) INSTALL_DEPS=1 ;;
    --check-only)   CHECK_ONLY=1 ;;
    --skip-mujoco)  SKIP_MUJOCO=1 ;;
    -h|--help)
      sed -n '2,10p' "$0"
      exit 0
      ;;
    *)
      echo "[auto] Unknown option: $arg (use --help)"
      exit 1
      ;;
  esac
done

echo "================================================================"
echo " HEXAPOD_SIMULATION_SICK_SLAM - Universal Auto-Setup"
echo " Detected OS : Ubuntu $UBU_VER ($UBU_NAME)"
echo " Repo Root   : $REPO_ROOT"
echo "================================================================"

# --- Conflict diagnostics (never silently mix ROS 1 / ROS 2 / Conda) ---
if [ -n "${CONDA_PREFIX:-}" ]; then
  echo "[warn] Conda environment active: $CONDA_PREFIX"
  echo "       For native ROS 2 builds, run: conda deactivate  (or use source scripts/env_isolate.sh ros2)"
fi
if [ -n "${ROS_DISTRO:-}" ]; then
  echo "[info] Pre-sourced ROS_DISTRO detected: $ROS_DISTRO"
fi
if [ -n "${VIRTUAL_ENV:-}" ]; then
  echo "[warn] Python virtualenv active: $VIRTUAL_ENV (isolate ROS builds via scripts/env_isolate.sh)"
fi

check_tool() {
  local label="$1" bin="$2"
  if command -v "$bin" >/dev/null 2>&1; then
    echo "  [OK] $label -> $(command -v "$bin")"
  else
    echo "  [--] $label not found"
  fi
}

if [ "$CHECK_ONLY" -eq 1 ]; then
  echo "[check] Installed toolchains:"
  check_tool "git" git
  check_tool "python3" python3
  check_tool "uv" uv
  check_tool "conda" conda
  check_tool "docker" docker
  check_tool "nvidia-smi" nvidia-smi
  check_tool "matlab" matlab
  check_tool "octave" octave
  echo "[check] /opt/ros distros:"
  ls -1 /opt/ros 2>/dev/null || echo "  (none installed in /opt/ros)"
  if [ -x "$HOME/isaacsim/python.sh" ]; then
    echo "  [OK] Isaac Sim -> $HOME/isaacsim/python.sh"
  else
    echo "  [--] Isaac Sim not found at \$HOME/isaacsim/python.sh"
  fi
  echo "[check] For zero-conflict multi-version use: source scripts/env_isolate.sh [ros1|ros2|mujoco|isaac|matlab|clean]"
  exit 0
fi

install_ros1_deps() {
  local distro="$1"
  local py_prefix="python3"
  if [ "$distro" = "melodic" ]; then
    py_prefix="python"
  fi
  local pkgs=(
    "ros-${distro}-desktop-full"
    "ros-${distro}-ros-control"
    "ros-${distro}-ros-controllers"
    "ros-${distro}-gazebo-ros-control"
    "ros-${distro}-joint-state-publisher-gui"
    "ros-${distro}-teleop-twist-keyboard"
    "ros-${distro}-slam-toolbox"
    "ros-${distro}-xacro"
    "${py_prefix}-catkin-tools"
    "${py_prefix}-rosdep"
  )
  if [ "$INSTALL_DEPS" -eq 1 ]; then
    echo "[auto] Installing ROS 1 $distro packages via apt..."
    sudo apt-get update
    sudo apt-get install -y "${pkgs[@]}"
  else
    echo "[auto] Missing deps command (re-run with --install-deps to run automatically):"
    echo "  sudo apt-get install -y ${pkgs[*]}"
  fi
}

install_ros2_deps() {
  local distro="$1"
  local pkgs=(
    "ros-${distro}-desktop-full"
    "python3-colcon-common-extensions"
    "python3-rosdep"
    "ros-${distro}-ros-gz"
    "ros-${distro}-gz-ros2-control"
    "ros-${distro}-ros2-control"
    "ros-${distro}-ros2-controllers"
    "ros-${distro}-joint-state-publisher-gui"
    "ros-${distro}-xacro"
    "ros-${distro}-slam-toolbox"
    "ros-${distro}-teleop-twist-keyboard"
  )
  if [ "$INSTALL_DEPS" -eq 1 ]; then
    echo "[auto] Installing ROS 2 $distro packages via apt..."
    sudo apt-get update
    sudo apt-get install -y "${pkgs[@]}"
  else
    echo "[auto] Missing deps command (re-run with --install-deps to run automatically):"
    echo "  sudo apt-get install -y ${pkgs[*]}"
  fi
}

build_ros1_ws() {
  local distro="$1"
  if [ -f "/opt/ros/$distro/setup.bash" ]; then
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_DISTRO ROS_ROOT ROS_PACKAGE_PATH ROS_VERSION
    # shellcheck disable=SC1090
    source "/opt/ros/$distro/setup.bash"
    (cd "$REPO_ROOT/ros1_ws" && catkin_make)
  else
    echo "[warn] /opt/ros/$distro/setup.bash not found yet."
    echo "       See docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md or use Docker: docker compose -f docker/docker-compose.yml run --rm $distro"
  fi
}

build_ros2_ws() {
  local distro="$1"
  bash "$REPO_ROOT/scripts/setup_ros2_meshes.sh"
  if [ -f "/opt/ros/$distro/setup.bash" ]; then
    unset ROS_MASTER_URI ROS_ROOT ROS_PACKAGE_PATH ROS_VERSION
    # shellcheck disable=SC1090
    source "/opt/ros/$distro/setup.bash"
    (cd "$REPO_ROOT/ros2_ws" && colcon build --symlink-install)
  else
    echo "[warn] /opt/ros/$distro/setup.bash not found yet."
    echo "       See docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md or use Docker: docker compose -f docker/docker-compose.yml run --rm jazzy"
  fi
}

case "$UBU_VER" in
  18.04*)
    echo "[auto] Target: ROS 1 Melodic + Gazebo Classic 9 + RViz 1 (EOL: consider Docker melodic)"
    install_ros1_deps melodic
    build_ros1_ws melodic
    ;;
  20.04*)
    echo "[auto] Target: ROS 1 Noetic + Gazebo Classic 11 + RViz 1 (EOL: consider Docker noetic or RoboStack)"
    install_ros1_deps noetic
    build_ros1_ws noetic
    ;;
  22.04*)
    echo "[auto] Target: ROS 2 Humble + Gazebo Fortress (ros_gz) + RViz2 + SLAM Toolbox"
    install_ros2_deps humble
    build_ros2_ws humble
    ;;
  24.04*)
    echo "[auto] Target: ROS 2 Jazzy + Gazebo Harmonic (ros_gz) + RViz2 + SLAM Toolbox"
    # Kilted Kaiju was also targeted at 24.04 (non-LTS)
    if [ -f /opt/ros/kilted/setup.bash ] && [ ! -f /opt/ros/jazzy/setup.bash ]; then
      install_ros2_deps kilted
      build_ros2_ws kilted
    else
      install_ros2_deps jazzy
      build_ros2_ws jazzy
    fi
    ;;
  26.*|27.*|25.*)
    echo "[auto] Target: ROS 2 Lyrical Luth LTS (2026) / Makoa Mata-mata (May 2027) / Rolling + Modern Gazebo"
    echo "[note] ROS 2 Makoa Mata-mata (May 2027) is not yet frozen as of Dec 2026; Rolling tracks its API."
    FOUND_DISTRO=""
    for d in makoa lyrical kilted rolling jazzy; do
      if [ -f "/opt/ros/$d/setup.bash" ]; then
        FOUND_DISTRO="$d"
        break
      fi
    done
    if [ -n "$FOUND_DISTRO" ]; then
      echo "[auto] Detected installed ROS 2 distro: $FOUND_DISTRO"
      install_ros2_deps "$FOUND_DISTRO"
      build_ros2_ws "$FOUND_DISTRO"
    else
      install_ros2_deps lyrical
      build_ros2_ws lyrical
    fi
    ;;
  *)
    echo "[auto] Unrecognized Ubuntu '$UBU_VER' - linking ROS 2 meshes only."
    echo "       Recommended: Docker (docker/docker-compose.yml) or isolated MuJoCo venv."
    bash "$REPO_ROOT/scripts/setup_ros2_meshes.sh"
    ;;
esac

if [ "$SKIP_MUJOCO" -eq 0 ]; then
  echo "[auto] Setting up isolated MuJoCo RL virtual environment..."
  bash "$REPO_ROOT/scripts/setup_mujoco_venv.sh"
else
  echo "[auto] Skipping MuJoCo RL venv (--skip-mujoco)."
fi

echo ""
echo "[auto] COMPLETE! Quick launchers (conflict-free):"
echo "  source scripts/env_isolate.sh ros2     # or ros1 | mujoco | isaac | matlab | clean"
echo "  bash scripts/launch_rviz.sh            # RViz / RViz2"
echo "  bash scripts/launch_gazebo.sh          # Gazebo Classic / Modern Gazebo"
echo "  bash scripts/launch_slam.sh            # SICK SLAM Arena + SLAM Toolbox"
echo "  bash scripts/launch_mujoco.sh          # MuJoCo Physics + IMU-Stabilized Showcase"
echo "  bash scripts/launch_isaac.sh           # NVIDIA Isaac Sim (4.x / 5.x / 2026)"
echo "  matlab/README.md                       # MATLAB R2021a-R2026b+ & Simulink setup"
