#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Conflict-Free Environment Switcher & Sanitizer for HEXAPOD_SIMULATION_SICK_SLAM
# MUST be sourced (not executed):
#   source scripts/env_isolate.sh clean
#   source scripts/env_isolate.sh ros1 [melodic|noetic|conda]
#   source scripts/env_isolate.sh ros2 [humble|jazzy|kilted|lyrical|makoa|rolling]
#   source scripts/env_isolate.sh mujoco
#   source scripts/env_isolate.sh isaac
#   source scripts/env_isolate.sh matlab
#
# Prevents ROS 1 / ROS 2 / Conda / Python venv / Isaac Sim / MATLAB library & PYTHONPATH collisions
# with any other robotics project on the same Ubuntu machine!

if [ "${BASH_SOURCE[0]}" = "$0" ]; then
  echo "ERROR: Source this script instead of running it directly:"
  echo "  source scripts/env_isolate.sh [clean|ros1|ros2|mujoco|isaac|matlab] [distro]"
  exit 1
fi

_HEX_REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
_HEX_MODE="${1:-clean}"
_HEX_ARG="${2:-auto}"

_hex_sanitize() {
  # Deactivate Python venv if active
  if [ -n "${VIRTUAL_ENV:-}" ] && declare -F deactivate >/dev/null 2>&1; then
    deactivate || true
  fi
  # Deactivate Conda stack cleanly so system GCC/libstdc++/Python stay clean
  while [ -n "${CONDA_PREFIX:-}" ] && command -v conda >/dev/null 2>&1; do
    conda deactivate >/dev/null 2>&1 || break
  done

  unset ROS_DISTRO ROS_ROOT ROS_PACKAGE_PATH ROS_VERSION ROS_PYTHON_VERSION
  unset ROS_MASTER_URI ROS_HOSTNAME ROS_IP ROS_LOCALHOST_ONLY ROS_DOMAIN_ID RMW_IMPLEMENTATION
  unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
  unset GAZEBO_MASTER_URI GAZEBO_MODEL_PATH GAZEBO_PLUGIN_PATH GAZEBO_RESOURCE_PATH GAZEBO_IP
  unset IGN_IP IGN_GAZEBO_RESOURCE_PATH GZ_SIM_RESOURCE_PATH GZ_IP
  unset PYTHONPATH LD_LIBRARY_PATH LD_PRELOAD PKG_CONFIG_PATH

  # Remove only Conda, venv, and /opt/ros segments from PATH while preserving MATLAB, CUDA, Cargo, etc.
  local _clean_path=""
  local _IFS_OLD="$IFS"
  IFS=":"
  for _entry in $PATH; do
    case "$_entry" in
      ""|*/anaconda*|*/miniconda*|*/mambaforge*|*/miniforge*|/opt/ros/*|*/.venv/bin|*/venv/bin)
        ;;
      *)
        _clean_path="${_clean_path:+$_clean_path:}$_entry"
        ;;
    esac
  done
  IFS="$_IFS_OLD"
  export PATH="${_clean_path:-/usr/local/bin:/usr/bin:/bin}"
  unset _clean_path _entry _IFS_OLD
}

_hex_sanitize

case "$_HEX_MODE" in
  clean)
    echo "[env_isolate] Shell sanitized (no ROS, Conda, venv, PYTHONPATH, or LD_LIBRARY_PATH active)."
    ;;

  ros1)
    export ROS_HOME="$_HEX_REPO_ROOT/.ros"
    export ROS_MASTER_URI="http://127.0.0.1:11311"
    export ROS_IP="127.0.0.1"
    export GAZEBO_MASTER_URI="http://127.0.0.1:11345"
    export GAZEBO_IP="127.0.0.1"
    export IGN_IP="127.0.0.1"
    mkdir -p "$ROS_HOME"

    if [ "$_HEX_ARG" = "conda" ] || { [ "$_HEX_ARG" = "auto" ] && [ ! -f /opt/ros/noetic/setup.bash ] && [ ! -f /opt/ros/melodic/setup.bash ]; }; then
      _ENV_NAME="${ROS1_CONDA_ENV:-hexapod_ros1}"
      if command -v conda >/dev/null 2>&1 || [ -f "$HOME/anaconda3/etc/profile.d/conda.sh" ] || [ -f "$HOME/miniconda3/etc/profile.d/conda.sh" ]; then
        for _cs in "$HOME/anaconda3/etc/profile.d/conda.sh" "$HOME/miniconda3/etc/profile.d/conda.sh" "$HOME/mambaforge/etc/profile.d/conda.sh"; do
          if [ -f "$_cs" ]; then
            # shellcheck disable=SC1090
            source "$_cs"
            break
          fi
        done
        conda activate "$_ENV_NAME"
        [ -f "$_HEX_REPO_ROOT/ros1_ws/devel/setup.bash" ] && source "$_HEX_REPO_ROOT/ros1_ws/devel/setup.bash"
        echo "[env_isolate] ROS 1 Conda RoboStack active ($_ENV_NAME)."
      else
        echo "[env_isolate] No native ROS 1 or Conda found. Use: docker compose -f docker/docker-compose.yml run --rm noetic"
      fi
    else
      _DISTRO="$_HEX_ARG"
      if [ "$_DISTRO" = "auto" ]; then
        for _d in noetic melodic; do
          [ -f "/opt/ros/$_d/setup.bash" ] && _DISTRO="$_d" && break
        done
      fi
      if [ -f "/opt/ros/$_DISTRO/setup.bash" ]; then
        # shellcheck disable=SC1090
        source "/opt/ros/$_DISTRO/setup.bash"
        [ -f "$_HEX_REPO_ROOT/ros1_ws/devel/setup.bash" ] && source "$_HEX_REPO_ROOT/ros1_ws/devel/setup.bash"
        echo "[env_isolate] ROS 1 '$_DISTRO' isolated & active (ROS_MASTER_URI=$ROS_MASTER_URI)."
      else
        echo "[env_isolate] /opt/ros/$_DISTRO/setup.bash not found."
      fi
    fi
    ;;

  ros2)
    export ROS_DOMAIN_ID="${HEXAPOD_ROS_DOMAIN_ID:-42}"
    _DISTRO="$_HEX_ARG"
    if [ "$_DISTRO" = "auto" ]; then
      for _d in makoa lyrical kilted jazzy humble rolling; do
        [ -f "/opt/ros/$_d/setup.bash" ] && _DISTRO="$_d" && break
      done
    fi
    if [ -f "/opt/ros/$_DISTRO/setup.bash" ]; then
      # shellcheck disable=SC1090
      source "/opt/ros/$_DISTRO/setup.bash"
      [ -f "$_HEX_REPO_ROOT/ros2_ws/install/setup.bash" ] && source "$_HEX_REPO_ROOT/ros2_ws/install/setup.bash"
      echo "[env_isolate] ROS 2 '$_DISTRO' isolated & active (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)."
    else
      echo "[env_isolate] ROS 2 '$_DISTRO' not installed under /opt/ros/. Try Docker: docker compose -f docker/docker-compose.yml run --rm jazzy"
    fi
    ;;

  mujoco)
    export OMP_NUM_THREADS=1
    if [ -f "$_HEX_REPO_ROOT/mujoco_rl/.venv/bin/activate" ]; then
      # shellcheck disable=SC1091
      source "$_HEX_REPO_ROOT/mujoco_rl/.venv/bin/activate"
      echo "[env_isolate] MuJoCo RL virtualenv active ($VIRTUAL_ENV)."
    else
      echo "[env_isolate] MuJoCo venv missing. Run: bash scripts/setup_mujoco_venv.sh"
    fi
    ;;

  isaac)
    export OMNI_KIT_ACCEPT_EULA=YES
    export ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
    echo "[env_isolate] Clean Isaac Sim shell ready (no Conda/ROS PYTHONPATH conflicts)."
    echo "              ISAACSIM_PATH=$ISAACSIM_PATH"
    echo "              Launch: bash scripts/launch_isaac.sh --mode walk"
    ;;

  matlab)
    # Prevent MATLAB's bundled libstdc++.so.6 / libexpat from colliding with system ROS/OpenGL
    if [ -f /usr/lib/x86_64-linux-gnu/libstdc++.so.6 ]; then
      export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libstdc++.so.6"
    fi
    export ROS_DOMAIN_ID="${HEXAPOD_ROS_DOMAIN_ID:-42}"
    echo "[env_isolate] Clean MATLAB shell ready (LD_PRELOAD set to system libstdc++ to avoid ROS/GL clashes)."
    echo "              Start MATLAB: matlab -desktop -sd '$_HEX_REPO_ROOT/matlab'"
    echo "              Batch example: matlab -batch \"addpath('$_HEX_REPO_ROOT/matlab'); hexapod_kinematics_demo\""
    ;;

  *)
    echo "[env_isolate] Unknown mode '$_HEX_MODE'."
    echo "  Usage: source scripts/env_isolate.sh [clean|ros1|ros2|mujoco|isaac|matlab] [distro]"
    ;;
esac

unset _HEX_REPO_ROOT _HEX_MODE _HEX_ARG _DISTRO _ENV_NAME _cs _d
