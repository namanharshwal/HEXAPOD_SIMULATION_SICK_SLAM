<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
# Fresh Ubuntu to Running Hexapod Simulation - Complete Zero-to-Hero Setup Guide

This guide takes you from a **brand-new PC or freshly installed Ubuntu system** (18.04 through 26.04 LTS / 2027) all the way to running **RViz/RViz2, Gazebo Classic / Modern Gazebo, SICK LiDAR SLAM, MuJoCo RL, NVIDIA Isaac Sim, and MATLAB/Simulink** - with **zero version conflicts** alongside any other projects on your machine.

> **Read First - Honest Support Notes (December 2026):**
> - **Ubuntu 18.04 (Melodic) & 20.04 (Noetic)** are End-of-Life (EoL). For those legacy ROS 1 stacks, **Docker** (`melodic` / `noetic`) or **Conda RoboStack** (`noetic`) is strongly recommended over bare-metal apt installs.
> - **Ubuntu 26.04 LTS (Resolute Raccoon) + ROS 2 Lyrical Luth LTS** (released May 2026, supported to May 2031) is the recommended modern native pairing.
> - **ROS 2 2027 (Makoa Mata-mata, planned May 2027)** is **not yet frozen or released**. Target `ros2_2027` (`osrf/ros:rolling-desktop-full`) tracks upstream Rolling until May 2027; switch `ROS2_2027_DISTRO=makoa` once officially published.
> - **MATLAB (`matlab/`)** requires a licensed MathWorks install (R2021a-R2026b+) and was authored cleanly for cross-release compatibility without local MATLAB runtime testing in this repo's build host.

---

## Which Path Should You Pick?

| Your Goal | Recommended Setup Path | Conflict Risk |
| :--- | :--- | :---: |
| Fresh PC today (best long-term native choice) | **Ubuntu 24.04 LTS + ROS 2 Jazzy** (or **26.04 LTS + Lyrical Luth LTS**) | Low |
| Already have another ROS/Python/CUDA project on host | **Path B: Docker** (`docker/docker-compose.yml`) | **ZERO** |
| Want legacy ROS 1 Gazebo Classic 11 + Lab 505 on Ubuntu 22.04-26.04 | **Path C: Conda RoboStack** (`hexapod_ros1`) or **Docker `noetic`** | **ZERO** |
| Want fast MuJoCo physics & PPO RL training only | **Path C: `uv`/venv** (`mujoco_rl/.venv`) or **Docker `mujoco`** | **ZERO** |
| Want photorealistic RTX LiDAR + multi-environment autonomy | **Path D: NVIDIA Isaac Sim 4.5 / 5.x / 2026** (RTX GPU required) | Low (`env_isolate.sh isaac`) |
| Want kinematics plots, URDF import, A\* maps, or Simscape | **Path E: MATLAB R2021a-R2026b+** (`matlab/`) | Low (`env_isolate.sh matlab`) |

---

## Part 1 - Installing Ubuntu from Scratch (Fresh Machine / Dual-Boot)

### 1.1 Recommended Hardware
- **RViz / Gazebo / MuJoCo CPU-only:** 4+ CPU cores, 16 GB RAM, 40 GB free SSD.
- **Isaac Sim (RTX ray-traced LiDAR & PBR warehouses):** NVIDIA **RTX GPU** (RTX 3060 / 4050+ recommended, **>= 6-8 GB VRAM**), 32 GB RAM recommended (16 GB minimum), **100+ GB free NVMe SSD**.

### 1.2 Download ISO & Create Bootable USB
1. Download the official Ubuntu Desktop ISO from `https://ubuntu.com/download/desktop` (recommended: **Ubuntu 24.04 LTS** for widest Isaac Sim + Jazzy support today, or **Ubuntu 26.04 LTS** for Lyrical Luth LTS through 2031).
2. Verify SHA256 checksum on your download machine, then flash an **8+ GB USB drive** using **Balena Etcher** (Windows/macOS/Linux), **Rufus** (Windows, GPT/UEFI), or on Linux:
   ```bash
   # Replace /dev/sdX with your actual USB device (check with `lsblk` first!)
   sudo dd if=ubuntu-24.04-desktop-amd64.iso of=/dev/sdX bs=4M status=progress oflag=sync
   ```

### 1.3 BIOS / UEFI Checklist
- Enter BIOS (`F2` / `F10` / `F12` / `Del`).
- Disable **Fast Boot** (and disable Windows *Fast Startup* if dual-booting).
- Set SATA mode to **AHCI** (not Intel RST/RAID) if Ubuntu doesn't detect your NVMe drive.
- Disable **Secure Boot** if you plan to install third-party NVIDIA DKMS drivers without signing keys (or enroll the MOK key during Ubuntu install).
- Boot from USB -> choose **Try or Install Ubuntu** -> connect Wi-Fi -> check **"Install third-party software for graphics and Wi-Fi hardware"** -> reboot and remove USB.

### 1.4 First-Boot Update, Essential Tools & Display Check
```bash
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y \
  git curl wget ca-certificates gnupg lsb-release software-properties-common \
  build-essential cmake ninja-build pkg-config python3-pip python3-venv \
  libgl1 libegl1 libglfw3 mesa-utils ffmpeg x11-xserver-utils

# Verify X11/XWayland display variable for GUI simulators (should print :0 or :1)
echo "DISPLAY=$DISPLAY  SESSION=$XDG_SESSION_TYPE"
```

### 1.5 NVIDIA GPU Driver Setup (Required for Isaac Sim & Fast Gazebo/RViz)
```bash
ubuntu-drivers devices
sudo ubuntu-drivers install
sudo reboot
```
After reboot, confirm the driver works:
```bash
nvidia-smi
```
> **Note on Wayland vs X11:** On Ubuntu 22.04-26.04, if Gazebo Classic, RViz1, or Isaac Sim shows a black window under Wayland, log out, click the gear icon on the login screen, and select **"Ubuntu on Xorg"**.

---

## Part 2 - Clone This Repository & Run System Audit

```bash
git clone https://github.com/namanharshwal/HEXAPOD_SIMULATION_SICK_SLAM.git
cd HEXAPOD_SIMULATION_SICK_SLAM

# Audit your OS, existing ROS distros, Docker, Conda, uv, GPU, Isaac Sim, and MATLAB:
bash scripts/setup_auto.sh --check-only
```

---

## Part 3 - Path A: Native Ubuntu ROS 1 / ROS 2 Installation (18.04 - 2027)

### A1. Ubuntu 22.04 (Humble) / 24.04 (Jazzy / Kilted) / 26.04 (Lyrical Luth LTS) / Rolling (2027 Preview)
First add the official ROS 2 apt repository (choose your distro name):

```bash
# Pick ONE matching your Ubuntu version:
#   Ubuntu 22.04 -> ROS_DISTRO_NAME=humble
#   Ubuntu 24.04 -> ROS_DISTRO_NAME=jazzy     (or kilted)
#   Ubuntu 26.04 -> ROS_DISTRO_NAME=lyrical   (LTS through May 2031!)
#   2027 Preview -> ROS_DISTRO_NAME=rolling   (tracks Makoa Mata-mata planned May 2027)
ROS_DISTRO_NAME=jazzy

# Install ros-apt-source package (official modern method for 24.04/26.04+, works on 22.04 too):
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y \
  "ros-${ROS_DISTRO_NAME}-desktop-full" \
  python3-colcon-common-extensions python3-rosdep \
  "ros-${ROS_DISTRO_NAME}-ros-gz" \
  "ros-${ROS_DISTRO_NAME}-gz-ros2-control" \
  "ros-${ROS_DISTRO_NAME}-ros2-control" \
  "ros-${ROS_DISTRO_NAME}-ros2-controllers" \
  "ros-${ROS_DISTRO_NAME}-joint-state-publisher-gui" \
  "ros-${ROS_DISTRO_NAME}-xacro" \
  "ros-${ROS_DISTRO_NAME}-slam-toolbox" \
  "ros-${ROS_DISTRO_NAME}-teleop-twist-keyboard"

sudo rosdep init 2>/dev/null || true
rosdep update
```

Build the hexapod workspace + MuJoCo venv cleanly (without polluting `~/.bashrc`!):
```bash
bash scripts/setup_auto.sh --install-deps
```

> **Multi-Project Safety Tip:** Avoid hard-coding `source /opt/ros/.../setup.bash` in `~/.bashrc` if you juggle multiple ROS versions or Conda/Python/MATLAB projects. Instead, open a terminal and run:
> ```bash
> source scripts/env_isolate.sh ros2 jazzy    # or humble | lyrical | kilted | rolling | makoa
> bash scripts/launch_rviz.sh
> bash scripts/launch_gazebo.sh
> bash scripts/launch_slam.sh
> ```

### A2. Ubuntu 20.04 (ROS 1 Noetic) or 18.04 (ROS 1 Melodic) - Legacy Native
> Both 18.04 and 20.04 are **End-of-Life**. Prefer **Path B (Docker)** or **Path C (Conda RoboStack)** on newer Ubuntu releases.

On an existing native Ubuntu 20.04 / 18.04 machine:
```bash
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
curl -s https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
sudo apt update
bash scripts/setup_auto.sh --install-deps
source scripts/env_isolate.sh ros1
bash scripts/launch_rviz.sh
```

---

## Part 4 - Path B: Docker Containers (ZERO Conflicts on ANY OS / Version!)

Docker isolates Ubuntu, ROS, Gazebo, Python, and system libraries completely so **nothing ever collides with your other projects**.

### 4.1 Install Docker Engine + Compose Plugin (Fresh Ubuntu)
```bash
sudo apt update && sudo apt install -y ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc
echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) stable" \
  | sudo tee /etc/apt/sources.list.d/docker.list > /dev/null
sudo apt update
sudo apt install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
sudo usermod -aG docker "$USER"
newgrp docker
docker --version && docker compose version
```

### 4.2 Run ANY Generation in One Command (with GUI Forwarding!)
```bash
# Allow local Docker containers to open RViz / Gazebo / MuJoCo windows:
xhost +local:docker

# Pick ANY container (host OS does NOT matter!):
docker compose -f docker/docker-compose.yml run --rm melodic     # Ubuntu 18.04 + ROS 1 Melodic + Gazebo 9
docker compose -f docker/docker-compose.yml run --rm noetic      # Ubuntu 20.04 + ROS 1 Noetic + Gazebo 11
docker compose -f docker/docker-compose.yml run --rm humble      # Ubuntu 22.04 + ROS 2 Humble + Fortress
docker compose -f docker/docker-compose.yml run --rm jazzy       # Ubuntu 24.04 + ROS 2 Jazzy + Harmonic
docker compose -f docker/docker-compose.yml run --rm ros2_2026   # Ubuntu 26.04 + ROS 2 Lyrical Luth LTS
docker compose -f docker/docker-compose.yml run --rm ros2_2027   # ROS 2 Rolling (tracks Makoa May 2027)
docker compose -f docker/docker-compose.yml run --rm mujoco      # MuJoCo 500 Hz + PPO RL showcase

# Override distro for 2026/2027 containers anytime:
ROS2_2026_DISTRO=kilted docker compose -f docker/docker-compose.yml build ros2_2026
ROS2_2027_DISTRO=makoa  docker compose -f docker/docker-compose.yml build ros2_2027  # once released May 2027
```

---

## Part 5 - Path C: Virtual Environments (Zero Conflict Without Docker!)

### C1. Isolated MuJoCo + PPO RL Virtual Environment (`uv` or `python3 -m venv`)
Works on Ubuntu **18.04 through 27.x** without touching system Python or ROS:
```bash
# Recommended: install uv (fast Python 3.11 manager)
curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"

# Create isolated mujoco_rl/.venv & auto-generate MJCF models from URDF:
bash scripts/setup_mujoco_venv.sh

# Launch interactively (or switch shell cleanly):
bash scripts/launch_mujoco.sh showcase     # 6-speed smooth/tripod IMU-leveled showcase
bash scripts/launch_mujoco.sh seated       # 12 zero-load seated gestures on 11 spikes
bash scripts/launch_mujoco.sh rl           # Pretrained 1.5M-step PPO policy
bash scripts/launch_mujoco.sh eval         # Benchmark all 9 RL modes
```

### C2. Isolated Conda RoboStack ROS 1 Noetic (Runs Alongside Host ROS 2!)
Run **ROS 1 Noetic + Gazebo Classic 11 + RViz 1 + Lab 505 autonomous nav** on Ubuntu 22.04 / 24.04 / 26.04 without disturbing host ROS 2:
```bash
# Install Miniforge (lightweight Conda/Mamba) if you don't already have Conda:
curl -L -O "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh"
bash Miniforge3-Linux-x86_64.sh

# Create isolated env 'hexapod_ros1':
bash scripts/setup_conda_noetic.sh

# Activate cleanly in isolation (strips ROS 2 env vars automatically!):
source scripts/env_isolate.sh ros1 conda
cd ros1_ws && catkin_make && cd ..
bash scripts/launch_rviz.sh ros1
```
> **Known Conda Gazebo 11 TBB Note:** If `gzserver` aborts inside `pthread_mutex_lock` (TBB 2021.13 vs 2022 ABI mismatch), launch Lab 505 with `simulate_scan:=true` or use `docker compose -f docker/docker-compose.yml run --rm noetic`.

### C3. Everyday Switching Between Projects (`scripts/env_isolate.sh`)
Whenever you switch between **this project** and **any other ROS/Conda/Python/MATLAB project**, run:
```bash
source scripts/env_isolate.sh clean          # wipes ROS, Conda, venv, PYTHONPATH, LD_LIBRARY_PATH
source scripts/env_isolate.sh ros2 jazzy     # sets ROS_DOMAIN_ID=42 (no topic cross-talk!)
source scripts/env_isolate.sh ros1 noetic    # clean ROS 1 shell
source scripts/env_isolate.sh mujoco         # isolated MuJoCo venv
source scripts/env_isolate.sh isaac          # clean Isaac Sim shell (no Conda clash)
source scripts/env_isolate.sh matlab         # system libstdc++ preload fix + ROS_DOMAIN_ID=42
```

---

## Part 6 - Path D: NVIDIA Isaac Sim (4.2 / 4.5 / 5.x / 2026)

1. Confirm `nvidia-smi` succeeds and **X11 (`$DISPLAY`)** is active.
2. Always exit Conda and ROS first:
   ```bash
   source scripts/env_isolate.sh isaac
   ```
3. Install Isaac Sim (4.5 standalone tarball into `~/isaacsim`, or via pip in a clean Python 3.10/3.11 venv):
   ```bash
   # Option 1 (Standalone): extract NVIDIA Isaac Sim release to ~/isaacsim
   # Option 2 (pip in clean venv):
   uv venv --python 3.10 ~/isaacsim_venv
   uv pip install --python ~/isaacsim_venv/bin/python 'isaacsim[all,extscache]>=4.5.0' \
     --extra-index-url https://pypi.nvidia.com
   ```
4. Launch the Hexapod REV 3.0 inside Isaac Sim:
   ```bash
   bash scripts/launch_isaac.sh --mode walk --gait wave
   bash isaac_sim/hexapod_isaac_factory/launch_dtw_warehouse.sh
   bash isaac_sim/hexapod_isaac_factory/launch_army_extreme.sh
   ```

---

## Part 7 - Path E: MATLAB & Simulink Ready Setup (R2021a - R2026b+)

See full details in [`matlab/README.md`](../matlab/README.md):

1. Install **MATLAB** (R2021a-R2026b+) from MathWorks. Optional toolboxes unlock extra demos:
   - *Base MATLAB only:* `hexapod_params.m`, `hexapod_kinematics_demo.m`, `load_maps_and_astar_demo.m`
   - *Robotics System Toolbox:* `load_hexapod_urdf.m` (all 69 STL meshes, zero ROS needed!)
   - *Navigation Toolbox:* automatic `binaryOccupancyMap` + `plannerAStarGrid` overlay
   - *ROS Toolbox:* `ros_bridge_example.m` (ROS 1 & ROS 2 pub/sub monitor)
   - *Simscape Multibody:* `smimport(fullfile(tempdir, 'hexapod_spider_rev3_matlab.urdf'))`
2. Launch conflict-free on Ubuntu (fixes bundled `libstdc++.so.6` crashes with ROS/Mesa/Conda):
   ```bash
   source scripts/env_isolate.sh matlab
   matlab -desktop -sd "$PWD/matlab"
   ```

---

## Part 8 - End-to-End Verification Checklist

```bash
# 1. Check OS & installed toolchains:
bash scripts/setup_auto.sh --check-only

# 2. Verify MuJoCo kinematics & pretrained 1.5M-step RL benchmark (no GPU required):
bash scripts/launch_mujoco.sh eval

# 3. Verify ROS 2 RViz2 / Gazebo / SLAM (in isolated shell):
source scripts/env_isolate.sh ros2
bash scripts/launch_rviz.sh

# 4. Verify ROS 1 / Lab 505 map (via Conda RoboStack or Docker noetic):
docker compose -f docker/docker-compose.yml run --rm noetic

# 5. Verify MATLAB kinematics (if MATLAB installed):
source scripts/env_isolate.sh matlab
matlab -batch "addpath('matlab'); hexapod_kinematics_demo(false);"
```

---

## Part 9 - Common Version-Conflict Troubleshooting

| Symptom | Root Cause | Exact Fix |
| :--- | :--- | :--- |
| `No module named 'rclpy'` or wrong Python version | Conda or `.venv` active while running ROS 2 | `source scripts/env_isolate.sh ros2` |
| `GLIBCXX_3.4.xx not found` / `MESA-LOADER failed` | Conda or MATLAB `libstdc++.so.6` shadowing system driver | `source scripts/env_isolate.sh matlab` (or `clean`) |
| Two ROS 2 projects receive each other's `/scan` or `/joint_states` | Shared default `ROS_DOMAIN_ID=0` | `scripts/env_isolate.sh ros2` isolates to `ROS_DOMAIN_ID=42` |
| `gzserver` aborts in `pthread_mutex_lock` under Conda | Conda `tbb 2022` vs Gazebo `tbb 2021.13` ABI shift | Pass `simulate_scan:=true` or use Docker `noetic` |
| `GLFW error` / `cannot open display` in MuJoCo | Headless server or missing `$DISPLAY` | `export MUJOCO_GL=egl` (or check `echo $DISPLAY` / `xhost +local:docker`) |
| `ros-melodic-*` / `ros-noetic-*` apt 404 on old ISO | Ubuntu 18.04 / 20.04 reached EoL | Use `docker compose run --rm melodic` / `noetic` or Conda RoboStack |
| `colcon build` says CMake `< 3.5` unsupported | CMake 4.x on Ubuntu 26.04+/Rolling | Already fixed (`cmake_minimum_required(VERSION 3.16)` in `ros2_ws/`) |
| Isaac Sim crashes on startup with Python import error | ROS or Conda `PYTHONPATH` leaked into Kit | `source scripts/env_isolate.sh isaac` before running `launch_isaac.sh` |
