#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Isolated MuJoCo Physics & RL virtual environment installer (works on Ubuntu 18.04-27.x & Linux/macOS)
set -e
# Prevent active ROS / Conda Python packages from leaking into the venv build
unset PYTHONPATH ROS_DISTRO ROS_ROOT ROS_PACKAGE_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MJ_DIR="$REPO_ROOT/mujoco_rl"
VENV_DIR="$MJ_DIR/.venv"

if command -v uv >/dev/null 2>&1; then
  echo "[setup_mujoco_venv] Creating Python 3.11 venv via uv..."
  uv venv --python 3.11 "$VENV_DIR"
  uv pip install --python "$VENV_DIR/bin/python" -r "$MJ_DIR/requirements.txt"
else
  PY="${PYTHON_BIN:-python3}"
  echo "[setup_mujoco_venv] Creating venv via $PY..."
  "$PY" -m venv "$VENV_DIR"
  "$VENV_DIR/bin/pip" install --upgrade pip
  "$VENV_DIR/bin/pip" install -r "$MJ_DIR/requirements.txt"
fi

echo "[setup_mujoco_venv] Generating MuJoCo MJCF models (field 4.50 kg & CAD 3.22 kg)..."
"$VENV_DIR/bin/python" "$MJ_DIR/build_mjcf.py" --mass-mode field --out "$MJ_DIR/assets/hexapod_spider_rev3_field.xml"
"$VENV_DIR/bin/python" "$MJ_DIR/build_mjcf.py" --mass-mode cad   --out "$MJ_DIR/assets/hexapod_spider_rev3_cad.xml"
echo "[setup_mujoco_venv] READY! Run: bash scripts/launch_mujoco.sh"
