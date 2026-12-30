<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
# Simulation Compatibility Matrix (Ubuntu 18.04 - 27.x / ROS 1 & ROS 2 through 2027)

> **Honest Status Summary (December 2026):**
> - **Fully supported & verified architectures:** Ubuntu **18.04** (Melodic), **20.04** (Noetic), **22.04** (Humble), **24.04** (Jazzy & Kilted), **26.04 LTS** (Lyrical Luth LTS, released May 2026), **MuJoCo RL** (`uv`/venv or Docker), **NVIDIA Isaac Sim 4.5** (plus 4.2/5.x/2026 auto-detect), and **Docker containers** for every generation.
> - **2027 Preview (NOT yet frozen/released):** **ROS 2 Makoa Mata-mata (M-release)** is scheduled for **May 2027** (Ubuntu 26.04 target, EoL Dec 2028). Until May 2027, `docker compose` target `ros2_2027` tracks `osrf/ros:rolling-desktop-full` (Rolling Ridley). Package formats (`format="3"`), `cmake_minimum_required(VERSION 3.16)`, `ros_gz`, and pure `rclpy` nodes are already forward-compatible, though final binary guarantees only happen once Makoa freezes.
> - **MATLAB / Simulink (`matlab/`):** Pure MATLAB scripts written for **R2021a-R2026b+**. Not runtime-tested inside this Linux build host (no licensed MATLAB/Octave installed here); see [`matlab/README.md`](../matlab/README.md).
> - **Never mix ROS 1 + ROS 2 + Conda + MATLAB in the same shell:** Use `source scripts/env_isolate.sh <mode>` or Docker containers!

| Ubuntu Version | Codename | Native ROS / ROS 2 Distro | Support Window | Gazebo Version | RViz | MuJoCo RL | Isaac Sim | Docker Service |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **18.04 LTS** | Bionic Beaver | ROS 1 **Melodic** (Py 2.7) | EoL (use Docker) | Gazebo Classic **9** | RViz 1 | Py 3.11 via `uv`/Docker | Use newer OS | `melodic` |
| **20.04 LTS** | Focal Fossa | ROS 1 **Noetic** (Py 3.8) | EoL (Docker / Conda) | Gazebo Classic **11** | RViz 1 | Native `uv` venv | 4.0-4.2 (legacy) | `noetic` |
| **22.04 LTS** | Jammy Jellyfish | ROS 2 **Humble** (Py 3.10) | LTS to May 2027 | Gazebo **Fortress** (`ros_gz`) | RViz2 | Native `uv` venv | 4.2 / 4.5 / 5.x | `humble` |
| **24.04 LTS** | Noble Numbat | ROS 2 **Jazzy** (Py 3.12) | LTS to May 2029 | Gazebo **Harmonic** (`ros_gz`) | RViz2 | Native `uv` venv | 4.5 / 5.x / 2026 | `jazzy` |
| **24.04 LTS** | Noble Numbat | ROS 2 **Kilted Kaiju** (Py 3.12) | Non-LTS (EoL late 2026) | Gazebo **Ionic** (`ros_gz`) | RViz2 | Native `uv` venv | 4.5 / 5.x / 2026 | `ros2_2026` (`ROS2_2026_DISTRO=kilted`) |
| **26.04 LTS** | Resolute Raccoon | ROS 2 **Lyrical Luth** | **LTS to May 2031** | Modern Gazebo (`ros_gz`) | RViz2 | Native `uv` venv | 5.x / 2026 | `ros2_2026` (default `lyrical`) |
| **26.04 / 2027** | Resolute / 27.x | ROS 2 **Makoa Mata-mata** *(May 2027)* / **Rolling** | Preview (planned May 2027) | Modern Gazebo (`ros_gz`) | RViz2 | Native `uv` venv | 5.x / 2026+ | `ros2_2027` (tracks `rolling`) |

## Zero-Conflict Multi-Project Isolation Options

Pick whichever isolation method matches your machine:

1. **Docker (`docker/docker-compose.yml`)** - **Best zero-conflict option** for running Melodic, Noetic, Humble, Jazzy, Kilted, Lyrical, Rolling/2027, or MuJoCo side-by-side on ANY host OS without altering system libraries.
2. **Shell Isolator (`scripts/env_isolate.sh`)** - Sanitizes `ROS_*`, `AMENT_*`, `COLCON_*`, `PYTHONPATH`, `LD_LIBRARY_PATH`, `LD_PRELOAD`, Conda, and venv before switching modes (`ros1`, `ros2`, `mujoco`, `isaac`, `matlab`, `clean`). Sets `ROS_DOMAIN_ID=42` by default so other ROS 2 projects do not cross-talk.
3. **Python Virtual Environment (`scripts/setup_mujoco_venv.sh`)** - Isolates MuJoCo, Gymnasium, PyTorch, and Stable-Baselines3 inside `mujoco_rl/.venv/` (strips active `PYTHONPATH`/`ROS_*` during creation).
4. **Conda RoboStack (`scripts/setup_conda_noetic.sh`)** - Runs **ROS 1 Noetic + Gazebo Classic 11 + RViz 1** inside an isolated Conda env (`hexapod_ros1`) on Ubuntu 22.04/24.04/26.04 without touching host ROS 2.
   - *Known Conda ABI note:* If `libgazebo_transport.so.11` ships against `tbb 2021.13` while Conda resolves `tbb 2022.x`, `gzserver` can abort in `pthread_mutex_lock`. Pass `simulate_scan:=true` to `lab505_autonomous_nav.launch`, compile `gazebo_ros_pkgs` against `tbb 2021.13`, or use `docker compose run --rm noetic`.

## See Full Step-by-Step Fresh Install Guide
Start from a blank PC, USB installer, BIOS/Secure Boot, and NVIDIA drivers all the way to running every simulator & MATLAB:
- [`docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md`](FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md)
- [`matlab/README.md`](../matlab/README.md)
