# Simulation Compatibility Matrix (Ubuntu 18.04 – 26.04 · 2018–2026)

| Ubuntu Version | Codename | Native ROS / ROS 2 Distro | Gazebo Version | RViz | MuJoCo RL | Isaac Sim | Container |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **18.04 LTS** | Bionic Beaver | ROS 1 **Melodic** (Py 2.7) | Gazebo Classic **9** | RViz 1 | Python 3.11 via `uv`/Docker | Use Docker on newer OS | `docker/Dockerfile.ubuntu18_melodic` |
| **20.04 LTS** | Focal Fossa | ROS 1 **Noetic** (Py 3.8) | Gazebo Classic **11** | RViz 1 | Native venv (`uv`) | Isaac Sim 4.0–4.2 (legacy) | `docker/Dockerfile.ubuntu20_noetic` |
| **22.04 LTS** | Jammy Jellyfish | ROS 2 **Humble** (Py 3.10) | Gazebo **Fortress** (`ros_gz`) | RViz2 | Native venv (`uv`) | Isaac Sim 4.2 / 4.5 / 5.x | `docker/Dockerfile.ubuntu22_humble` |
| **24.04 LTS** | Noble Numbat | ROS 2 **Jazzy** (Py 3.12) | Gazebo **Harmonic** (`ros_gz`) | RViz2 | Native venv (`uv`) | Isaac Sim 4.5 / 5.x / 2026 | `docker/Dockerfile.ubuntu24_jazzy` |
| **26.04 LTS** | Resolute Raccoon | ROS 2 **Kilted / Lyrical / Rolling** | Gazebo **Jetty** (`ros_gz`) | RViz2 | Native venv (`uv`) | Isaac Sim 5.x / 2026 | `docker/Dockerfile.ubuntu26_ros2` |

## Conda RoboStack ROS 1 Noetic on Ubuntu 22.04 / 24.04 / 26.04
If you want **ROS 1 Gazebo Classic 11 + RViz 1** on Ubuntu 22.04–26.04 without Docker or disturbing your host ROS 2 install:
1. Run `bash scripts/setup_conda_noetic.sh` (creates isolated Conda env `hexapod_ros1`).
2. Always sanitize ROS 2 environment variables (`ROS_DISTRO`, `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`, `PYTHONPATH`, `LD_LIBRARY_PATH`) — `scripts/launch_rviz.sh`, `launch_gazebo.sh`, and `launch_slam.sh` do this automatically.
3. **Known Conda ABI note:** If `libgazebo_transport.so.11` ships against `tbb 2021.13` while Conda resolves `tbb 2022.x`, `gzserver` can assert inside `pthread_mutex_lock`. Rebuild `gazebo_ros_pkgs` against `tbb 2021.13` headers (`-isystem`), or use `docker/Dockerfile.ubuntu20_noetic` where all ABIs match natively.
