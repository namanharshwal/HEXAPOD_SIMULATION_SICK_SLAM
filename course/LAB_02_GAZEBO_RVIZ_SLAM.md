<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
# Lab 02 — Gazebo Physics, Simulated SICK LiDAR & Indoor SLAM

## Objectives
1. Spawn the 18-DOF hexapod inside the shared 10 m × 10 m indoor SLAM arena (`worlds/hexapod_slam_lab.*`).
2. Inspect simulated SICK multiScan-class `/scan` (`720` samples, `360°`, `0.05–30 m`, `20 Hz`) and `/imu/data` (`100 Hz`).
3. Build a 2D occupancy grid map using `slam_toolbox` and drive through the arena with `teleop_twist_keyboard`.

## Hands-On Tasks
1. **Launch full SLAM sim:** `bash scripts/launch_slam.sh`
2. In a second terminal, run `teleop_twist_keyboard` (`i`/`,` fwd/back, `j`/`l` rotate, `u`/`o` strafe, `k` stop).
3. Drive a full loop around the two asymmetric pillars (`pillar_nw`, `pillar_se`) to observe **loop closure** in RViz/RViz2!
4. Save the map (`rosrun map_server map_saver -f my_map` in ROS 1, or `ros2 run nav2_map_server map_saver_cli -f my_map` in ROS 2).

## Check Questions
- What happens to the generated map when you switch from `imu_body_stabilizer` (`0.6°` roll) to an unstabilized bobbing gait (`3.3°` roll, `15 mm` heave)?
