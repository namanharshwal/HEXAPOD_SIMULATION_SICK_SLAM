#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Launch Hexapod REV 3.0 Autonomous Mapping -> A* Waypoint Navigation in official
# NVIDIA Isaac Sim 4.5 environments: hospital | office | warehouse_forklifts
set -e
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
ISAAC_SIM_DIR="$(cd "$HERE/.." && pwd)"

unset CONDA_PREFIX CONDA_SHLVL CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER PYTHONPATH
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"

ISAAC_PY=""
for cand in \
  "${ISAACSIM_PATH:-}/python.sh" \
  "$HOME/isaacsim/python.sh" \
  "$HOME/.local/share/ov/pkg/isaac-sim-2026"*/*python.sh \
  "$HOME/.local/share/ov/pkg/isaac-sim-5."*/*python.sh \
  "$HOME/.local/share/ov/pkg/isaac-sim-4."*/*python.sh; do
  if [ -x "$cand" ]; then
    ISAAC_PY="$cand"
    break
  fi
done

if [ -z "$ISAAC_PY" ]; then
  echo "ERROR: NVIDIA Isaac Sim not found. Export ISAACSIM_PATH=/path/to/isaacsim"
  exit 1
fi

if [ ! -f "$ISAAC_SIM_DIR/assets/hexapod_rev3.usd" ]; then
  echo "[launch_multi_env] Converting Hexapod REV 3.0 URDF -> USD first..."
  "$ISAAC_PY" "$ISAAC_SIM_DIR/convert_urdf_to_usd.py"
fi

echo "[launch_multi_env] Launching Hexapod multi-env autonomy ($*)..."
exec "$ISAAC_PY" "$HERE/hexapod_isaac_factory/run_multi_env_autonomy.py" "$@"
