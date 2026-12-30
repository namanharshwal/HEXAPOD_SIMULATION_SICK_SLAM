# NVIDIA Isaac Sim & Isaac Lab Simulation Guide

This module runs the exact **18-DOF REV 3.0 Hexapod** (`4.50 kg` field mass, `1.471 N·m` RDS3115 MG drives, `±135°` tibia, `mu=1.8` rubber ball shoes) inside **NVIDIA Isaac Sim (4.x / 5.x / 2026)** with RTX LiDAR and optional ROS 2 Bridge.

## Prerequisites
- **OS:** Ubuntu 22.04 / 24.04 / 26.04 (or Docker `nvcr.io/nvidia/isaac-sim`)
- **GPU:** NVIDIA RTX GPU (8 GB+ VRAM recommended) with current NVIDIA drivers
- **Install option A (pip):** `pip install -r isaac_sim/requirements_isaac.txt --extra-index-url https://pypi.nvidia.com`
- **Install option B (standalone zip / container):** extract to `~/isaacsim` or export `ISAACSIM_PATH=/path/to/isaacsim`

## Quick Start
```bash
# 1. Convert URDF -> USD Articulation (RDS3115 MG limits auto-applied!)
bash isaac_sim/launch_isaac.sh --mode walk --gait wave

# 2. Try fast Tripod or Sit/Stand cycle
bash isaac_sim/launch_isaac.sh --mode walk --gait tripod --cycle-s 1.3
bash isaac_sim/launch_isaac.sh --mode sit_stand

# 3. Enable ROS 2 bridge for RViz2 + SLAM Toolbox
bash isaac_sim/launch_isaac.sh --mode walk --enable-ros2
```

## Parallel GPU RL (Isaac Lab)
Import `HEXAPOD_SPECS` or `build_isaaclab_articulation_cfg()` from `isaac_hexapod_cfg.py` to train across 1,024–4,096 parallel environments on GPU with exact domain parity to `mujoco_rl/`.
