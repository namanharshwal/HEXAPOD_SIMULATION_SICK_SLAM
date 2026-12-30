<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
# Lab 01 — Hexapod Kinematics, Frames & URDF Verification

## Objectives
1. Inspect the 34-link, 18-DOF REV 3.0 kinematic tree (`base_footprint → base_link → coxa → femur → tibia → foot_ball_link`).
2. Verify all 69 STL visual/collision meshes and joint limits (`coxa ±20°`, `femur ±75°`, `tibia ±135°`).
3. Derive the perpendicular-tibia Z-axis IK equation: `femur + tibia = 90°`.

## Hands-On Tasks
1. **Launch RViz / RViz2:** `bash scripts/launch_rviz.sh`
2. Set every leg to `(0°, +25°, +65°)` in `joint_state_publisher_gui` — measure foot height (`186.9 mm`).
3. Set every leg to `(0°, -45°, +135°)` — observe tibia remains `0.00°` vertical at `85.9 mm`!
4. Run `check_urdf ros1_ws/src/hexapod_spider_description/urdf/hexapod_spider_description.urdf`.

## Check Questions
- Why does `femur + tibia = 90°` guarantee zero radial foot slip during pure vertical Z-axis motion?
- How many coplanar landing spikes exist on `base_bottom.STL` and what is their exact `z_min`? *(Answer: 11 spikes at `-0.08190 m`.)*
