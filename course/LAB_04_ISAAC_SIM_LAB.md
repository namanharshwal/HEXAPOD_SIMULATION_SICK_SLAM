<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
# Lab 04 — NVIDIA Isaac Sim, RTX LiDAR & Parallel GPU RL (Isaac Lab)

## Objectives
1. Convert the REV 3.0 URDF into a physics-ready USD Articulation (`RDS3115 MG`: `1.471 N·m`, `kp=25.0`, `kd=1.2`, `±135°` tibia).
2. Run the interactive Isaac Sim standalone script (`wave`, `tripod`, and `sit_stand` modes).
3. Stream `/scan`, `/point_cloud2`, `/imu/data`, `/joint_states`, and `/tf` to ROS 2 RViz2 / SLAM Toolbox.

## Hands-On Tasks
1. `bash scripts/launch_isaac.sh --mode walk --gait wave`
2. Compare chassis roll/pitch between Isaac Sim PhysX and MuJoCo `gestures_live.py`.
3. Enable `--enable-ros2` and verify `/scan` and `/tf` arrive inside RViz2.
4. Inspect `isaac_sim/isaac_hexapod_cfg.py` and design a 1,024-environment Isaac Lab terrain curriculum!
