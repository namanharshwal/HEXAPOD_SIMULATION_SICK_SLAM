#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Launches MuJoCo 3D Interactive Simulation (builds MJCF automatically if missing!)
# Modes: showcase (default) | seated | sit_stand | train | eval
set -e
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MJ_DIR="$REPO_ROOT/mujoco_rl"
PY="$MJ_DIR/.venv/bin/python"
MODE="${1:-showcase}"
shift 2>/dev/null || true

if [ ! -x "$PY" ]; then
  bash "$REPO_ROOT/scripts/setup_mujoco_venv.sh"
fi

if [ ! -f "$MJ_DIR/assets/hexapod_spider_rev3_field.xml" ]; then
  "$PY" "$MJ_DIR/build_mjcf.py" --mass-mode field --out "$MJ_DIR/assets/hexapod_spider_rev3_field.xml"
fi

export OMP_NUM_THREADS=1
case "$MODE" in
  showcase)   exec "$PY" "$MJ_DIR/gestures_live.py" --gesture showcase --speed smooth "$@" ;;
  seated)     exec "$PY" "$MJ_DIR/sit_gestures_live.py" "$@" ;;
  sit_stand)  exec "$PY" "$MJ_DIR/sit_stand_live.py" --mode cycle "$@" ;;
  rl)         exec "$PY" "$MJ_DIR/gestures_live.py" --gesture showcase --use-rl --residual-scale 0.14 "$@" ;;
  train)      exec "$PY" "$MJ_DIR/train_ppo.py" "$@" ;;
  eval)       exec "$PY" "$MJ_DIR/eval_policy.py" --model "$MJ_DIR/pretrained/omni_rev3_v2/best_model.zip" --vecnorm "$MJ_DIR/pretrained/omni_rev3_v2/vecnormalize.pkl" --residual-scale 0.14 "$@" ;;
  *)          echo "Usage: $0 [showcase|seated|sit_stand|rl|train|eval] [extra args...]"; exit 1 ;;
esac
