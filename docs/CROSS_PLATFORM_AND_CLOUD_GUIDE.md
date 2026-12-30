<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
# Cross-Platform, WSL2, macOS, ARM64 & Headless Cloud Guide

Run `HEXAPOD_SIMULATION_SICK_SLAM` everywhere — not just native Ubuntu desktops!

## 1. Windows 11 / Windows 10 (WSL2 + WSLg GUI + GPU)
1. In PowerShell (Admin):
   ```powershell
   wsl --install -d Ubuntu-24.04
   ```
2. Install the latest **NVIDIA Game Ready / Studio Windows driver** (do *not* install Linux kernel drivers inside WSL2 — CUDA/OpenGL passes through automatically!).
3. Inside WSL2 Ubuntu:
   ```bash
   git clone https://github.com/namanharshwal/HEXAPOD_SIMULATION_SICK_SLAM.git
   cd HEXAPOD_SIMULATION_SICK_SLAM
   make test          # verify integrity, meshes, maps & kinematics
   make setup         # builds MuJoCo venv (+ ROS 2 if installed)
   make mujoco        # opens native 3D GUI via WSLg!
   ```
4. **Docker Desktop** with WSL2 backend enabled lets you run `make docker-noetic`, `make docker-humble`, `make docker-jazzy`, `make docker-2026`, or `make docker-2027` seamlessly.

## 2. macOS (Apple Silicon M1–M4 & Intel)
- **MuJoCo Physics + PPO RL (Native & Fast):**
  ```bash
  conda env create -f mujoco_rl/environment.yml
  conda activate hexapod_mujoco
  python mujoco_rl/build_mjcf.py --mass-mode field
  python mujoco_rl/gestures_live.py --gesture showcase --speed smooth
  ```
- **MATLAB R2021a–R2026b+:** Works natively (`addpath('matlab'); hexapod_kinematics_demo()`).
- **ROS 1 / ROS 2 / Gazebo:** Use **Docker Desktop** (note: GUI forwarding requires XQuartz + `xhost +localhost`, or run headless).
- **NVIDIA Isaac Sim:** Requires an NVIDIA RTX Linux/Windows host (not supported on Apple Silicon).

## 3. Linux ARM64 (Jetson Orin / Raspberry Pi 5 — Simulation Only)
- Use `mujoco_rl/environment.yml` or `scripts/setup_mujoco_venv.sh` for CPU kinematics/evaluation (`make rl-eval`).
- Use `MUJOCO_GL=osmesa` or `egl` when running without a monitor.
- ROS 2 Docker images (`ros2_2026` / `jazzy`) support multi-arch ARM64 builds natively.

## 4. Headless Cloud Servers / HPC / CI (No Monitor)
```bash
# Offscreen GPU EGL rendering (preferred when NVIDIA GPU exists):
MUJOCO_GL=egl bash scripts/launch_mujoco.sh eval

# Pure CPU offscreen rendering (no GPU required):
MUJOCO_GL=osmesa bash scripts/launch_mujoco.sh eval

# Automated CI / integrity check (runs in < 5 s with zero GUI):
make test
```

## 5. Isaac Sim Headless / Cloud Container
```bash
bash isaac_sim/hexapod_isaac_factory/launch_army_extreme.sh --headless
```
Or via NVIDIA's official container (`nvcr.io/nvidia/isaac-sim`) with `--gpus all --network host`.
