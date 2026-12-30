#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Auto-detects NVIDIA Isaac Sim (4.2, 4.5, 5.x, 2026) and launches HEXAPOD_SIMULATION_SICK_SLAM!
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"

ISAAC_PY=""
for cand in \
  "${ISAACSIM_PATH:-}/python.sh" \
  "$HOME/isaacsim/python.sh" \
  "$HOME/.local/share/ov/pkg/isaac-sim-2026"*/*python.sh \
  "$HOME/.local/share/ov/pkg/isaac-sim-5."*/*python.sh \
  "$HOME/.local/share/ov/pkg/isaac-sim-4."*/*python.sh \
  "/isaac-sim/python.sh"; do
  if [ -x "$cand" ]; then
    ISAAC_PY="$cand"
    break
  fi
done

if [ -z "$ISAAC_PY" ]; then
  echo "ERROR: NVIDIA Isaac Sim not found. Set ISAACSIM_PATH=/path/to/isaacsim or install via pip:"
  echo "  pip install 'isaacsim[all,extscache]>=4.5.0' --extra-index-url https://pypi.nvidia.com"
  exit 1
fi

if [ ! -f "$HERE/assets/hexapod_rev3.usd" ]; then
  echo "[launch_isaac] Converting URDF -> USD first..."
  "$ISAAC_PY" "$HERE/convert_urdf_to_usd.py"
fi

exec "$ISAAC_PY" "$HERE/run_isaac_sim.py" "$@"
