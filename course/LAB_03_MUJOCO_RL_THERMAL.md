<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
# Lab 03 — MuJoCo Contact Physics, Electro-Thermal Modeling & PPO RL

## Objectives
1. Build both `field` (`4.50 kg`) and `cad` (`3.22 kg`) MJCF models directly from the URDF via `build_mjcf.py`.
2. Explore Wave (5/6) vs Tripod (3/6) locomotion, IMU active leveling, and Joule heating `P = Σ (τ / Kt)² · Ra`.
3. Evaluate the included 1.5M-step PPO policy (`pretrained/omni_rev3_v2/`) and train your own variant!

## Hands-On Tasks
1. `bash scripts/launch_mujoco.sh showcase` — test live speed hotkeys (`Z` `ultra_calm`, `X` `smooth`, `C` `cruise`, `V` `brisk`, `B` `fast_tripod`, `N` `turbo_tripod`).
2. `bash scripts/launch_mujoco.sh seated` — inspect all 12 zero-load seated gestures on the 11 landing spikes.
3. `bash scripts/launch_mujoco.sh eval` — record tracking error, body tilt, stance count, and Joule Watts across all 9 command modes.
4. `bash scripts/launch_mujoco.sh train --timesteps 200000 --run-name lab03_ppo` — monitor `tensorboard --logdir mujoco_rl/logs`.

## Check Questions
- Why does `turbo_tripod` (`1.00 s`) consume **less** heat (`7.5 W`) than `brisk` Wave (`8.9 W`) under `10 Hz` framing?
- How does `ADS1115EncoderSim` (`20 Hz`, `125 µV/LSB`) affect policy robustness compared to ground-truth joint angles?
