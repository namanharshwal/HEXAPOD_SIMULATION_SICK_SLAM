# MATLAB & Simulink Suite (`HEXAPOD_SIMULATION_SICK_SLAM`)

Ready-to-run MATLAB scripts matching the exact **18-DOF Hexapod REV 3.0** URDF, kinematic limits, perpendicular-tibia Z-axis IK, electro-thermal model, and saved **Lab 505 / Isaac Sim** occupancy maps & 3D point clouds.

> **Compatibility & Honest Testing Note:** Scripts are written for **MATLAB R2021a–R2026b+** avoiding single-release syntax. Because MATLAB is not installed in the build host where this repo was generated, verify execution inside your licensed MATLAB installation (toolboxes needed are listed per script below).

## Included Scripts

| Script | Toolboxes Required | Purpose |
| :--- | :--- | :--- |
| [`hexapod_params.m`](hexapod_params.m) | **Base MATLAB only** | Single source of truth for REV 3.0 link lengths, `11`-spike sit (`-60.6° / +135°`), upright stand (`+25° / +65°`), masses, thermal constants & paths. |
| [`hexapod_kinematics_demo.m`](hexapod_kinematics_demo.m) | **Base MATLAB only** | Quintic minimum-jerk sit-to-stand Z-axis IK, perpendicular-tibia verification (`0.00°`), `RDS3115 MG` torque margin & Joule heat estimate plot. |
| [`load_hexapod_urdf.m`](load_hexapod_urdf.m) | Robotics System Toolbox | Rewrites `package://` mesh paths automatically and renders all 69 STL meshes in both **Stand** and **11-Spike Seated** poses via `importrobot`. |
| [`load_maps_and_astar_demo.m`](load_maps_and_astar_demo.m) | Base MATLAB *(+ Navigation Toolbox optional for `plannerAStarGrid`)* | Loads any saved `.pgm`/`.yaml` map & `.ply` 3D point cloud (`small_warehouse`, `factory`, `warehouse_forklifts`, `office`, `hospital`, `army_forest`, `army_extreme`, `lab_505_marik_center`) and plots the 2D map, A\* path, & height-colored 3D cloud. |
| [`ros_bridge_example.m`](ros_bridge_example.m) | ROS Toolbox | Clean starter connecting MATLAB to live `/joint_states`, `/scan`, and `/imu/data` over **ROS 2** (Humble/Jazzy/Kilted/Lyrical/Rolling) or **ROS 1** (Melodic/Noetic). |

## Conflict-Free Launch on Ubuntu (Avoids Conda / ROS `libstdc++` Crashes)

MATLAB bundles its own `libstdc++.so.6`, which can clash with ROS / OpenGL / Conda. Always launch via the isolator:

```bash
source scripts/env_isolate.sh matlab
matlab -desktop -sd "$PWD/matlab"
```

Or run headless batch verification:
```bash
source scripts/env_isolate.sh matlab
matlab -batch "addpath('matlab'); hexapod_kinematics_demo(false);"
matlab -batch "addpath('matlab'); load_maps_and_astar_demo('army_extreme');"
```

## Quick Start Inside MATLAB Command Window

```matlab
addpath(fullfile(pwd, 'matlab'));
p = hexapod_params();
hexapod_kinematics_demo();               % Base MATLAB (no toolbox needed)
load_maps_and_astar_demo('small_warehouse');
load_hexapod_urdf();                     % Requires Robotics System Toolbox
ros_bridge_example                       % Requires ROS Toolbox (edit mode='ros1'|'ros2')
```

## Simscape Multibody Import (Optional)

Once Robotics System Toolbox / Simscape Multibody is installed, generate a Simulink `.slx` physics model from the exact same patched URDF created by `load_hexapod_urdf`:

```matlab
load_hexapod_urdf(false);
smimport(fullfile(tempdir, 'hexapod_spider_rev3_matlab.urdf'));
```

## MATLAB R2021a–R2026b+ & ROS 2 Python Compatibility Tip
- MATLAB ROS Toolbox ships its own Python/DDS stack (`ROS_DOMAIN_ID=42` matches `scripts/env_isolate.sh ros2`).
- For **MATLAB R2024a–R2026b** connecting to **ROS 2 Jazzy / Lyrical / Rolling**: match `RMW_IMPLEMENTATION` (`rmw_fastrtps_cpp` or `rmw_cyclonedds_cpp`) in both terminals if discovery stalls.
- On **Ubuntu 24.04 / 26.04**, if MATLAB plots crash with `MESA-LOADER` or `GLIBCXX` errors, launching via `source scripts/env_isolate.sh matlab` sets `LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6` automatically.
