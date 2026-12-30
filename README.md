<!-- SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS) -->
<!-- SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved -->
<p align="center">
  <img src="assets/logo_hexapod_hero.png" alt="HEXAPOD_SIMULATION_SICK_SLAM — 18-DOF REV 3.0 URDF Hero Logo" width="100%" />
</p>

<h1 align="center">HEXAPOD_SIMULATION_SICK_SLAM</h1>
<p align="center">
  <strong>A Complete, Simulation-Only, Educational Robotics Course for an 18-DOF Hexapod Platform</strong><br/>
  <em>Kinematics · URDF / Xacro / MJCF / USD · RViz / RViz2 · Gazebo Classic &amp; Modern Gazebo · SICK-Class LiDAR SLAM · MuJoCo RL · NVIDIA Isaac Sim</em>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Purpose-Educational%20Simulation%20Only-00b894?style=for-the-badge" alt="Educational Simulation Only"/>
  <img src="https://img.shields.io/badge/Ubuntu-18.04%20|%2020.04%20|%2022.04%20|%2024.04%20|%2026.04%20|%202027-E95420?style=for-the-badge&logo=ubuntu&logoColor=white" alt="Ubuntu 18.04 to 2027"/>
  <img src="https://img.shields.io/badge/ROS-Melodic%20|%20Noetic%20|%20Humble%20|%20Jazzy%20|%20Kilted%20|%20Lyrical%20|%20Rolling-22314E?style=for-the-badge&logo=ros&logoColor=white" alt="ROS 1 & ROS 2"/>
  <img src="https://img.shields.io/badge/Simulators-RViz%20|%20Gazebo%20|%20MuJoCo%20|%20Isaac%20Sim%20|%20MATLAB-0984e3?style=for-the-badge" alt="Simulators"/>
  <img src="https://img.shields.io/badge/Copyright-All%20Rights%20Reserved%20%C2%A9%202026%20Naman%20Harshwal-d63031?style=for-the-badge" alt="All Rights Reserved © 2026 Naman Harshwal"/>
</p>

> **Educational & Simulation-Only Notice:** This repository contains **purely simulation code, CAD robot descriptions, physics environments, reinforcement learning curricula, and educational course material**. No real-hardware serial drivers, deployment bundles, research manuscripts, patents, or proprietary articles are included. Everything runs safely inside **RViz/RViz2, Gazebo, MuJoCo, and NVIDIA Isaac Sim** with zero physical hardware required.

---

## Flagship 4K UHD Launch Film — ETHICAL ROBOTICS × NAMAN HARSHWAL

[![ETHICAL ROBOTICS — HEXAPOD REV 3.0 4K UHD Showcase Film](videos/gifs/00_ethical_robotics_hexapod_ad.gif)](videos/00_ethical_robotics_hexapod_ad_full.mp4)

> **Autoplaying GIF (`5.3 MB`, `540×304`) — click to watch the full 4K UHD film [`videos/00_ethical_robotics_hexapod_ad_full.mp4`](videos/00_ethical_robotics_hexapod_ad_full.mp4) (`3840×2160 @ 30 fps`, `66.0 s`, `48 kHz` stereo AAC, `50.6 MB`)**
>
> A complete end-to-end **4K UHD 3D commercial & engineering showcase** produced by **ETHICAL ROBOTICS · Naman Harshwal**, combining:
> - **Opening & Finale (Native 4K Raytraced PBR):** Actual **REV 3.0 URDF** (`hexapod_rev3.usd`, all 69 real STL meshes) landing flush on all `11` spikes over a glowing cyan/gold studio plinth, rising with perpendicular tibia (`0.00°`), orbiting, and saluting!
> - **Act 01 — MuJoCo Physics & PPO RL:** `1.5M`-step PPO locomotion, sit-to-stand IK & `12` zero-load seated gestures.
> - **Act 02 — Gazebo 11 + RViz:** Real Lab 505 extruded walls alongside `45,000`-voxel 3D OctoMap & autonomous A* loop.
> - **Act 03 — NVIDIA Isaac Sim 4.5:** Live 3D point cloud + 2D occupancy map formation (`0% → 97.3%`) & real `small_warehouse_digital_twin.usd` autonomous docking.
> - **Act 04 — Sim-to-Real Physical Hardware:** 3-panel live triptych & dual-frame SLAM spotlight of the **real physical Hexapod REV 3.0** walking with the SICK `multiScan136` LiDAR and real-time 3D OctoMap!
> - **Original Audio:** Synthesized `120 BPM` cinematic stereo soundtrack with beat-synced risers & sub-drop hits at every transition.

<p align="center">
  <a href="videos/00_ethical_robotics_hexapod_ad_full.mp4">
    <img src="assets/ethical_robotics_ad_poster.png" alt="ETHICAL ROBOTICS — HEXAPOD REV 3.0 4K Film Poster" width="82%" />
  </a><br/>
  <em>Flagship 4K UHD showcase poster rendered natively from the actual REV 3.0 URDF (<code>hexapod_rev3.usd</code>).</em>
</p>

---

## Visual Gallery (Rendered Directly from the REV 3.0 URDF)

| Upright Stand (`Z = 186.9 mm`, `0.00°` Vertical Tibia) | Mid-Transition (`femur = 0°`, `tibia = +90°`) |
| :---: | :---: |
| ![Stand Pose](assets/gallery_stand_perpendicular.png) | ![Mid Transition](assets/gallery_mid_horizontal.png) |

| Flush Seated (`11` Coplanar Base Spikes on `Z = 0`) | Ground-Level `11`-Spike Contact Close-Up |
| :---: | :---: |
| ![Seated Pose](assets/gallery_sit_11spikes.png) | ![11 Spike Closeup](assets/gallery_spikes_closeup.png) |

<p align="center">
  <img src="assets/gallery_seated_gesture.png" alt="Seated Double-Wave Gesture on 11 Base Spikes" width="76%" /><br/>
  <em>Zero-load seated double front-paw wave perched squarely on all 11 landing spikes (<code>tilt = 0.00°</code>).</em>
</p>

---

## Demo Videos & Autonomous Navigation Showcases

### 1. NVIDIA Isaac Sim 4.5 — Live 3D Point Cloud & 2D Map Formation During Autonomous Mapping
[![NVIDIA Isaac Sim 4.5 — Live 3D Point Cloud + 2D Map Formation](videos/gifs/07_isaacsim_pointcloud_map_formation.gif)](videos/07_isaacsim_pointcloud_map_formation.mp4)

> **Autoplaying GIF (`5.3 MB`, `540×297`) — click to open full HD [`videos/07_isaacsim_pointcloud_map_formation.mp4`](videos/07_isaacsim_pointcloud_map_formation.mp4) (`1440×792`, H.264, `37.5 s`, `10.4 MB`)** — Dedicated **3-panel autonomous mapping broadcast** inside NVIDIA's official photorealistic **`small_warehouse_digital_twin.usd`**:
> - **Left (`760×712`):** Live unobstructed Isaac Sim RTX viewport of the halo-free 18-DOF Hexapod REV 3.0 undocking, performing its `360°` init sweep, and walking the full warehouse mapping loop past real racks, AprilTags, crates, purple bins & security cage.
> - **Top-Right (`680×356`):** Live orbiting **3D point cloud formation** (`0.12 m` height-colored voxels, `0 → 9,321`) with glowing `SICK multiScan136` laser fan rays carving walls & racks in real time.
> - **Bottom-Right (`680×356`):** Live north-up **2D Occupancy Grid map** (`0.06 m/px`, **`0% → 97.3%`** real-time ray carving), executed amber trail, magenta dock marker, progress bar & live telemetry (`3D Voxels`, `Scan Rays`, `Pose`, `Tibia°`).
>
> Re-run or re-record anytime with `bash isaac_sim/hexapod_isaac_factory/launch_dtw_mapping_showcase.sh` ([`record_dtw_mapping_formation.py`](isaac_sim/hexapod_isaac_factory/hexapod_isaac_factory/record_dtw_mapping_formation.py)).

<p align="center">
  <img src="assets/dtw_pointcloud_map_progression.png" alt="Isaac Sim 4.5 Autonomous 3D Point Cloud + 2D Map Formation Progression (36% -> 60.8% -> 83.1% -> 97.3%)" width="100%" /><br/>
  <em>Four-stage simultaneous 3D point cloud + 2D occupancy map formation inside NVIDIA's real <code>small_warehouse_digital_twin.usd</code>: <code>36.0%</code> (<code>1,691</code> voxels) → <code>60.8%</code> (<code>3,891</code>) → <code>83.1%</code> (<code>6,792</code>) → <code>97.3%</code> docked (<code>9,321</code> voxels, zero self-hit).</em>
</p>

### 2. NVIDIA Isaac Sim 4.5 — REAL Digital Twin Warehouse (`small_warehouse_digital_twin.usd`), Custom Dock & Halo-Free Autonomous A* Navigation
[![NVIDIA Isaac Sim 4.5 — Digital Twin Warehouse Autonomous Mapping & Docking](videos/gifs/06_isaacsim_digital_twin_warehouse.gif)](videos/06_isaacsim_digital_twin_warehouse.mp4)

> **Autoplaying GIF (`4.9 MB`) — click to open full HD [`videos/06_isaacsim_digital_twin_warehouse.mp4`](videos/06_isaacsim_digital_twin_warehouse.mp4) (`1280×792`, H.264, `82.5 s`, `9.1 MB`)** — Running inside NVIDIA's official photorealistic **`small_warehouse_digital_twin.usd`** (real steel pallet racks, AprilTags, `HESAI` / `DGX Station A100` / `DRIVE CONSTELLATION` crates, purple totes, hazard tape & wire-mesh office cage) with a **custom realistic brushed-aluminum industrial charging dock** at `(-3.80, -5.50)`, **zero fake blue octagon halo**, and a **realistic stride-matched 18-DOF Pentapod Wave gait** (`0.48 m/s`). Autonomously maps **`97.6%`** of the warehouse (**`9,877` height-colored 3D voxels**, exact `X=[-5.60, 0.50]`, `Y=[-6.46, 1.94]`), saves `small_warehouse_map.{pgm,yaml}` + `small_warehouse_pointcloud_3d.ply`, executes inflated A* waypoint following with gestures (`Right Wave`, `Sit + Double Wave + Clap`, `Salute + 360° Scan`), and docks smoothly back over the copper charging coil to sit flush on all `11` spikes!

<p align="center">
  <img src="assets/dtw_warehouse_map_overlay.png" alt="Digital Twin Warehouse 2D Map + 3D MultiScan136 Point Cloud + A* Loop" width="54%" /><br/>
  <em>Live-mapped 2D Occupancy Grid (<code>small_warehouse_map.pgm</code>, <code>0.06 m/px</code>) &amp; <code>9,877</code>-voxel height-colored 3D point cloud inside NVIDIA's real <code>small_warehouse_digital_twin.usd</code>, showing every rack upright, crate stack, purple bin pallet, security gate frame &amp; closed A* loop from <code>DOCK_HOME</code>.</em>
</p>

### 3. NVIDIA Isaac Sim 4.5 — Procedural 3D Factory Autonomous Mapping (`SICK multiScan136`) & A* Docking Loop
[![NVIDIA Isaac Sim 4.5 — 3D Factory Autonomous Mapping & A* Navigation](videos/gifs/05_isaacsim_factory_mapping_nav.gif)](videos/05_isaacsim_factory_mapping_nav.mp4)

> **Autoplaying GIF (`4.6 MB`) — click to open full HD [`videos/05_isaacsim_factory_mapping_nav.mp4`](videos/05_isaacsim_factory_mapping_nav.mp4) (`1280×796`, H.264, `91.5 s`, `12 MB`)** — Inside a custom procedural **`20 m × 16 m` 3D industrial factory** (docking station, 3-tier pallet racks, dual belt conveyor, CNC machining cell, central steel column, bollards & east loading bay), the **18-DOF Hexapod REV 3.0** boots seated flush on all `11` landing spikes at **`DOCK_HOME`**, stands vertically (`0°` tibia), autonomously maps **`97.0%`** of the factory (**`15,135` height-colored 3D voxels**, exact `X=[-4.00, 16.00]`, `Y=[-8.00, 8.00]`, `0%` self-hit / noise!), saves `factory_map.{pgm,yaml}` + `factory_pointcloud_3d.ply`, then executes an **autonomous A* waypoint mission** with real-robot-data gestures (`Right Paw Wave`, `Sit + Double Wave + Clap`, `Salute + 360° Scan`) and docks flush back at `DOCK_HOME`.

<p align="center">
  <img src="assets/factory_map_pointcloud_topdown.png" alt="Isaac Sim 3D Factory Mapped 2D Occupancy Grid + 3D Point Cloud + A* Loop" width="66%" /><br/>
  <em>Exact 2D Occupancy Grid (<code>factory_map.pgm</code>, <code>0.10 m/px</code>) &amp; <code>15,135</code>-voxel height-colored 3D point cloud mapped autonomously inside Isaac Sim 4.5 — clearly resolving all 4 safety bollards, central pillar, docking arch, pallet racks, dual conveyor line, CNC cell, electrical cabinets &amp; loading bay pallets.</em>
</p>

### 4. Real Lab 505 Map + 3D OctoMap Point Cloud Autonomous Navigation (Gazebo Classic + RViz)
[![Autonomous Navigation in Real Lab 505 Map — Gazebo Classic & RViz](videos/gifs/04_gazebo_rviz_lab505_nav.gif)](videos/04_autonomous_nav_lab505_gazebo_rviz.mp4)

> **Autoplaying GIF (`2.1 MB`, `960×398`) — click to open full HD [`videos/04_autonomous_nav_lab505_gazebo_rviz.mp4`](videos/04_autonomous_nav_lab505_gazebo_rviz.mp4) (`1920×796`, H.264, `90 s`, `3.1 MB`)** — Side-by-side **Gazebo Classic** (exact 2D-merged extruded Lab 505 walls, `0.99` RTF) and **RViz** (`377×500` real `/map`, `45,000` height-colored 3D OctoMap voxels from `lab_505_marik_center.bt`, live `360°` SICK `/scan`, cyan A* loop, amber trail, and Hexapod REV 3.0 executing sit/stand & real-robot-data gestures across 4 verified waypoints (`27.10 m`, `≥ 1.18 m` wall clearance)).

<p align="center">
  <img src="assets/lab505_map_octomap_overlay.png" alt="Lab 505 2D Map + 3D OctoMap Point Cloud Alignment (0.00 m Offset)" width="58%" /><br/>
  <em>Exact <code>0.00 m</code> alignment between the saved 2D occupancy map (<code>lab_505_marik_center.pgm</code>) and decoded 3D OctoMap point cloud (<code>lab_505_marik_center.bt</code>, <code>122,849</code> occupied voxels, <code>78.3%</code> within <code>±10 cm</code>) with the collision-free 4-waypoint A* mission loop.</em>
</p>

### 5. Isaac Sim 4.5 Multi-Environment Autonomous Mapping & Navigation Benchmarks (5 Diverse Worlds)

Using unified launchers ([`run_army_extreme_autonomy.py`](isaac_sim/hexapod_isaac_factory/hexapod_isaac_factory/run_army_extreme_autonomy.py), [`run_army_forest_autonomy.py`](isaac_sim/hexapod_isaac_factory/hexapod_isaac_factory/run_army_forest_autonomy.py), & [`run_multi_env_autonomy.py`](isaac_sim/hexapod_isaac_factory/hexapod_isaac_factory/run_multi_env_autonomy.py)), the **18-DOF Hexapod REV 3.0** autonomously boots from its realistic charging dock/outpost, maps each world (`SICK multiScan136` → live 3D point cloud + 2D grid), plans inflated **A\* routes** directly on its own map, performs gestures, and docks back flush on all `11` spikes:

| Environment (Official NVIDIA USD) | Autoplaying Live GIF (Click for Full 3-Panel MP4) | Final 2D Map + 3D Cloud + A\* Overlay | Stats |
| :--- | :---: | :---: | :--- |
| **EXTREME Army Off-Road**<br/>Rock steps, moguls, `+0.95 m` ridge, rubble scree, log hurdles & dry ravine (`convexHull` PhysX!) | [![EXTREME Army Off-Road Proving Ground GIF](videos/gifs/12_isaacsim_army_extreme_terrain.gif)](videos/12_isaacsim_army_extreme_terrain.mp4) | <img src="assets/army_extreme_map_overlay.png" width="240" alt="Extreme Army Terrain Topo Overlay"/> | **`9,649`** voxels · **`89.8%`** mapped · `max 24.3°` slope · `603` PhysX stone lifts · `0` bumper hits (`55.3 s`, `17.3 MB`) |
| **Army Forest Grassy Terrain**<br/>`Douglas_Fir`, `Hemlock`, `Beech`, `Boxwood` + `4,600` grass blades | [![Army Forest Grassy Terrain Recon GIF](videos/gifs/11_isaacsim_army_forest_recon.gif)](videos/11_isaacsim_army_forest_recon.mp4) | <img src="assets/army_forest_map_overlay.png" width="240" alt="Army Forest Map Overlay"/> | **`8,655`** voxels · **`81.0%`** mapped · `51.6 s` (`15.5 MB`) — rolling `36×36 m` meadow, IMU slope-following gait, slope-aware 2D map, solar outpost, sandbags, crates & rocks |
| **Industrial Forklift Warehouse**<br/>`warehouse_with_forklifts.usd` | [![Forklift Warehouse Autonomy GIF](videos/gifs/08_isaacsim_forklift_warehouse.gif)](videos/08_isaacsim_forklift_warehouse.mp4) | <img src="assets/forklift_warehouse_map_overlay.png" width="240" alt="Forklift Warehouse Map Overlay"/> | **`7,538`** voxels · **`78.9%`** mapped · `59.4 s` (`9.1 MB`) — sharply resolves pallet racks & both parked forklifts w/ forks |
| **Corporate Office**<br/>`office.usd` | [![Corporate Office Autonomy GIF](videos/gifs/09_isaacsim_office.gif)](videos/09_isaacsim_office.mp4) | <img src="assets/office_map_overlay.png" width="240" alt="Corporate Office Map Overlay"/> | **`19,536`** voxels · **`82.3%`** mapped · `51.6 s` (`9.5 MB`) — sunlit marble lobby, curved conference pod & indoor plants |
| **Hospital Atrium & Ward**<br/>`hospital.usd` | [![Hospital Autonomy GIF](videos/gifs/10_isaacsim_hospital.gif)](videos/10_isaacsim_hospital.mp4) | <img src="assets/hospital_map_overlay.png" width="240" alt="Hospital Map Overlay"/> | **`18,512`** voxels · **`73.6%`** mapped · `61.0 s` (`19 MB`) — atrium windows, waiting area, north ward rooms & east staircase |

### 6. Complete Live GIF & HD Video Gallery (4K Film · 8 Isaac Sim Worlds · Gazebo · RViz · MuJoCo)

| Simulator / Demo | Animated GIF Preview (Click for Full HD / 4K MP4) | GIF / MP4 Size | What It Shows |
| :--- | :---: | :---: | :--- |
| **4K UHD Launch Film** — Full 3D & Real Hardware | [![ETHICAL ROBOTICS 4K Launch Film GIF](videos/gifs/00_ethical_robotics_hexapod_ad.gif)](videos/00_ethical_robotics_hexapod_ad_full.mp4) | `5.3 MB` / `50.6 MB` | `3840×2160` @ `30 fps` + stereo soundtrack: 3D URDF hero landing, MuJoCo, Gazebo+RViz, Isaac Sim & 3 real robot videos |
| **Isaac Sim 4.5** — EXTREME Army Off-Road Terrain | [![EXTREME Army Terrain GIF](videos/gifs/12_isaacsim_army_extreme_terrain.gif)](videos/12_isaacsim_army_extreme_terrain.mp4) | `4.3 MB` / `17.3 MB` | `24.3°` ridge, moguls, rock steps, rubble scree, log hurdles & dry ravine (`9,649` voxels, `89.8%`, `603` PhysX foot lifts) |
| **Isaac Sim 4.5** — Army Forest Grassy Terrain | [![Army Forest Recon GIF](videos/gifs/11_isaacsim_army_forest_recon.gif)](videos/11_isaacsim_army_forest_recon.mp4) | `4.3 MB` / `15.5 MB` | Undulating forest hills, real NVIDIA trees/shrubs, `4,600` grass blades, sandbags, IMU slope-following & slope-aware SLAM (`8,655` voxels, `81.0%`) |
| **Isaac Sim 4.5** — Forklift Warehouse (Full Mission) | [![Forklift Warehouse GIF](videos/gifs/08_isaacsim_forklift_warehouse.gif)](videos/08_isaacsim_forklift_warehouse.mp4) | `3.8 MB` / `9.1 MB` | `warehouse_with_forklifts.usd`: `7,538` voxels, `78.9%` map & A* loop around both forklifts |
| **Isaac Sim 4.5** — Corporate Office (Full Mission) | [![Corporate Office GIF](videos/gifs/09_isaacsim_office.gif)](videos/09_isaacsim_office.mp4) | `5.4 MB` / `9.5 MB` | `office.usd`: `19,536` voxels, `82.3%` map & A* loop around central conference pod |
| **Isaac Sim 4.5** — Hospital Atrium & Ward (Full Mission) | [![Hospital GIF](videos/gifs/10_isaacsim_hospital.gif)](videos/10_isaacsim_hospital.mp4) | `5.5 MB` / `19 MB` | `hospital.usd`: `18,512` voxels, `73.6%` map, ward patrol w/ work-light & staircase mapping |
| **Isaac Sim 4.5** — Live 3D Cloud + 2D Map Formation | [![3D Point Cloud & 2D Map Formation GIF](videos/gifs/07_isaacsim_pointcloud_map_formation.gif)](videos/07_isaacsim_pointcloud_map_formation.mp4) | `5.3 MB` / `10.4 MB` | Dedicated 3-panel autonomous mapping (`0% → 97.3%`, `9,321` voxels, live 3D rays + orbiting cloud + 2D grid) |
| **Isaac Sim 4.5** — Real Digital Twin Warehouse | [![Digital Twin Warehouse GIF](videos/gifs/06_isaacsim_digital_twin_warehouse.gif)](videos/06_isaacsim_digital_twin_warehouse.mp4) | `4.9 MB` / `9.1 MB` | Official `small_warehouse_digital_twin.usd`, realistic dock, halo-free walking, `97.6%` SLAM map & A* loop |
| **Isaac Sim 4.5** — 3D Factory Mapping | [![Isaac Sim Factory GIF](videos/gifs/05_isaacsim_factory_mapping_nav.gif)](videos/05_isaacsim_factory_mapping_nav.mp4) | `4.6 MB` / `12 MB` | Offline procedural 3D factory (`15,135` voxels, `97.0%` cov), A* loop, gestures & dock return |
| **Gazebo Classic + RViz** — Lab 505 Autonomous Nav | [![Gazebo RViz Lab 505 GIF](videos/gifs/04_gazebo_rviz_lab505_nav.gif)](videos/04_autonomous_nav_lab505_gazebo_rviz.mp4) | `2.1 MB` / `3.1 MB` | Side-by-side real Lab 505 extruded walls + `/map` + `45k` 3D OctoMap + live `/scan` + A* loop |
| **MuJoCo** — Sit/Stand & PPO RL Teleop | [![MuJoCo Sit Stand Teleop GIF](videos/gifs/01_mujoco_sit_stand_teleop.gif)](videos/01_sit_stand_teleop_full.mp4) | `3.8 MB` / `4.9 MB` | Smooth 11-spike flush sit ↔ perpendicular-tibia stand (`Z=186.9 mm`), omni RL teleop & live HUD |
| **MuJoCo** — 12 Seated Gestures on 11 Spikes | [![MuJoCo Seated Gestures GIF](videos/gifs/02_mujoco_seated_gestures.gif)](videos/02_seated_gestures_showcase.mp4) | `4.7 MB` / `5.1 MB` | All 12 zero-load seated gestures perched on the 11 landing spikes (`0.00°` tilt) |
| **MuJoCo** — Complete Training & Demo Reel | [![MuJoCo Complete Demo GIF](videos/gifs/03_mujoco_complete_demo.gif)](videos/03_combined_complete_demo.mp4) | `3.8 MB` / `9.9 MB` | Full combined MuJoCo training, locomotion, sit/stand & gesture showcase reel |

---

## Table of Contents

- [Demo Videos & Autonomous Navigation Showcases](#demo-videos--autonomous-navigation-showcases)
- [Course Overview & Learning Outcomes](#course-overview--learning-outcomes)
- [Module 0 — Universal Ubuntu & ROS/ROS 2 Compatibility Matrix (18.04–2027)](#module-0--universal-ubuntu--rosros-2-compatibility-matrix-18042027)
- [Module 1 — Repository Architecture](#module-1--repository-architecture)
- [Module 2 — Quick-Start Setup (Fresh Ubuntu, Docker, Conda, venv, MATLAB)](#module-2--quick-start-setup-fresh-ubuntu-docker-conda-venv-matlab)
  - [Fresh Ubuntu to Running Sim Guide](#fresh-ubuntu-to-running-sim-guide)
  - [Cross-Platform (WSL2, macOS, ARM64, Cloud) & `Makefile`](#cross-platform-wsl2-macos-arm64-cloud--makefile)
  - [Option A: One-Command Auto-Setup (Native Ubuntu 18.04–27.x)](#option-a-one-command-auto-setup-native-ubuntu-180427x)
  - [Option B: Docker Containers (Any Ubuntu / Any ROS / Any OS)](#option-b-docker-containers-any-ubuntu--any-ros--any-os)
  - [Option C: Isolated Conda RoboStack ROS 1 Noetic (on Ubuntu 22.04–26.04)](#option-c-isolated-conda-robostack-ros-1-noetic-on-ubuntu-22042604)
  - [Option D: Standalone MuJoCo Physics & RL venv](#option-d-standalone-mujoco-physics--rl-venv)
  - [Option E: MATLAB & Simulink Suite (`matlab/`)](#option-e-matlab--simulink-suite-matlab)
- [Module 3 — Robot Anatomy, Frames, Masses & Actuator Specs](#module-3--robot-anatomy-frames-masses--actuator-specs)
- [Module 4 — Kinematics, Perpendicular-Tibia Z-Axis IK & 11-Spike Contact Geometry](#module-4--kinematics-perpendicular-tibia-z-axis-ik--11-spike-contact-geometry)
- [Module 5 — RViz & RViz2 Visualization](#module-5--rviz--rviz2-visualization)
- [Module 6 — Gazebo Classic (ROS 1) & Modern Gazebo `ros_gz` (ROS 2)](#module-6--gazebo-classic-ros-1--modern-gazebo-ros_gz-ros-2)
- [Module 7 — Simulated SICK MultiScan LiDAR & SLAM Toolbox Arena](#module-7--simulated-sick-multiscan-lidar--slam-toolbox-arena)
- [Module 8 — MuJoCo Physics, Sensor Simulation & Electro-Thermal Model](#module-8--mujoco-physics-sensor-simulation--electro-thermal-model)
- [Module 9 — Locomotion Mastery: Bob-Free Wave, Tripod & Closed-Loop IMU Leveling](#module-9--locomotion-mastery-bob-free-wave-tripod--closed-loop-imu-leveling)
- [Module 10 — Interactive Gestures (8 Single-Leg Standing + 12 Seated-Only)](#module-10--interactive-gestures-8-single-leg-standing--12-seated-only)
- [Module 11 — Reinforcement Learning with PPO (Included 1.5M-Step Policy + Custom Training)](#module-11--reinforcement-learning-with-ppo-included-15m-step-policy--custom-training)
- [Module 12 — NVIDIA Isaac Sim (4.x / 5.x / 2026) & Isaac Lab Parallel GPU RL](#module-12--nvidia-isaac-sim-4x--5x--2026--isaac-lab-parallel-gpu-rl)
- [Module 13 — Hands-On Course Labs & Curriculum Exercises](#module-13--hands-on-course-labs--curriculum-exercises)
- [Module 14 — Troubleshooting & Frequently Asked Questions](#module-14--troubleshooting--frequently-asked-questions)
- [License, Copyright, Security & Educational Disclaimer](#license-copyright-security--educational-disclaimer)

---

## Course Overview & Learning Outcomes

This self-contained project turns a high-fidelity **18-DOF articulated hexapod** (`34` URDF links, `69` STL meshes, `18` revolute servo joints, `20 Hz` simulated multiScan-class LiDAR, `100 Hz` IMU, and `16-bit` simulated joint potentiometer encoders) into a **unified four-simulator learning laboratory**.

By completing this course, you will learn how to:
1. **Model** an articulated legged robot consistently across **URDF/Xacro** (ROS 1 & ROS 2), **MJCF** (MuJoCo), and **USD Articulation** (NVIDIA Isaac Sim) from a single CAD source of truth.
2. **Validate** frames (`REP-103`), link inertias, collision proxies, exact `11`-spike landing contact geometry, and `270°` servo strokes in **RViz** and **RViz2**.
3. **Simulate** closed-loop physics, contact friction (`μ = 1.8` rubber ball shoes), PID position controllers, and torque saturation (`1.471 N·m` `RDS3115 MG`) in **Gazebo Classic 9/11**, **Modern Gazebo (Fortress/Harmonic/Jetty)**, **MuJoCo**, and **Isaac Sim PhysX**.
4. **Build maps** via **SLAM Toolbox** using simulated **SICK multiScan-class** 2D/3D LiDAR scans inside a custom indoor obstacle arena (`worlds/hexapod_slam_lab.*`).
5. **Design smooth, wobble-free gaits**: eliminate rotation heave bobbing, compare **5/6 Pentapod Wave** vs **3/6 Tripod** gaits, suppress jerk with C¹ raised-cosine swing curves + second-order accel clamps, and stabilize the top LiDAR deck with **closed-loop IMU active leveling** (`≤ 0.2°–0.7°` roll!).
6. **Train & evaluate RL policies** with **PPO** (`Stable-Baselines3` + `Gymnasium`) incorporating `20 Hz` quantized encoder feedback, domain randomization, and an **electro-thermal Joule heating penalty** (`P = Σ (τ / Kt)² · Ra`).
7. **Run across Ubuntu 18.04–26.04 LTS & 2027 (Rolling/Makoa preview) + MATLAB** cleanly with zero host environment conflicts via Docker, Conda RoboStack, `uv` venvs, and [`scripts/env_isolate.sh`](scripts/env_isolate.sh).

---

## Module 0 — Universal Ubuntu & ROS/ROS 2 Compatibility Matrix (18.04–2027)

> **Fresh PC Guide:** Starting from a blank machine? Follow [`docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md`](docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md) step-by-step (Ubuntu ISO/USB → BIOS/NVIDIA drivers → ROS 1/2 → Docker → Conda → `uv`/venv → Isaac Sim → MATLAB → troubleshooting).

| Ubuntu Version | Codename | Native ROS / ROS 2 | Support Status | Gazebo | RViz | MuJoCo RL | Isaac Sim | Docker Service |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **18.04 LTS** | Bionic Beaver | ROS 1 **Melodic** (Py 2.7) | EoL (prefer Docker) | Classic **9** | RViz 1 | `uv` / Docker Py 3.11 | Use newer OS | `melodic` |
| **20.04 LTS** | Focal Fossa | ROS 1 **Noetic** (Py 3.8) | EoL (Docker / Conda) | Classic **11** | RViz 1 | Native venv (`uv`) | 4.0–4.2 (legacy) | `noetic` |
| **22.04 LTS** | Jammy Jellyfish | ROS 2 **Humble** (Py 3.10) | LTS to May 2027 | **Fortress** (`ros_gz`) | RViz2 | Native venv (`uv`) | 4.2 / 4.5 / 5.x | `humble` |
| **24.04 LTS** | Noble Numbat | ROS 2 **Jazzy** (Py 3.12) | LTS to May 2029 | **Harmonic** (`ros_gz`) | RViz2 | Native venv (`uv`) | 4.5 / 5.x / 2026 | `jazzy` |
| **24.04 LTS** | Noble Numbat | ROS 2 **Kilted Kaiju** (Py 3.12) | Non-LTS (EoL late 2026) | **Ionic** (`ros_gz`) | RViz2 | Native venv (`uv`) | 4.5 / 5.x / 2026 | `ros2_2026` (`kilted`) |
| **26.04 LTS** | Resolute Raccoon | ROS 2 **Lyrical Luth** | **LTS to May 2031** | Modern (`ros_gz`) | RViz2 | Native venv (`uv`) | 5.x / 2026 | `ros2_2026` (default) |
| **26.04 / 2027** | Resolute / 27.x | ROS 2 **Makoa Mata-mata** *(May 2027)* / **Rolling** | Preview (not yet frozen) | Modern (`ros_gz`) | RViz2 | Native venv (`uv`) | 5.x / 2026+ | `ros2_2027` (`rolling`) |

> **Zero-Conflict Rule:** Never mix ROS 1, ROS 2, Conda, Isaac Sim, and MATLAB in the same shell. Run **`source scripts/env_isolate.sh [ros1|ros2|mujoco|isaac|matlab|clean]`** (or use **Docker**) so other projects on your computer are never disturbed!

Full compatibility & conflict-isolation notes live in [`docs/SIMULATION_COMPATIBILITY_MATRIX.md`](docs/SIMULATION_COMPATIBILITY_MATRIX.md) and [`docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md`](docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md).

---

## Module 1 — Repository Architecture

```text
HEXAPOD_SIMULATION_SICK_SLAM/
├── assets/                          # Hero URDF logo banner, gallery renders & map alignment graphic
├── videos/                          # Recorded MP4 demos (Lab 505 autonomous nav + 3 MuJoCo reels)
├── course/                          # 4 hands-on lab worksheets (URDF, SLAM, MuJoCo RL, Isaac)
├── docs/ci_workflow_template.yml    # Ready-to-enable GitHub Actions CI (copy to .github/workflows/ci.yml)
├── tests/test_repo_integrity.py     # Self-test suite (URDF/STL/YAML/PLY/parity/kinematics/no-secrets)
├── Makefile                         # One-word launcher (make check|test|setup|rviz|gazebo|slam|mujoco|isaac|matlab|docker-*)
├── pyproject.toml                   # Python tooling metadata (pytest / ruff)
├── docs/                            # Fresh-Ubuntu guide, 18.04–2027 matrix & cross-platform/cloud guide
│   ├── FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md
│   ├── CROSS_PLATFORM_AND_CLOUD_GUIDE.md
│   └── SIMULATION_COMPATIBILITY_MATRIX.md
├── matlab/                          # MATLAB R2021a–R2026b+ & Simscape suite (params, IK, URDF, maps, ROS)
│   ├── README.md
│   ├── hexapod_params.m
│   ├── hexapod_kinematics_demo.m
│   ├── load_hexapod_urdf.m
│   ├── load_maps_and_astar_demo.m
│   └── ros_bridge_example.m
├── docker/                          # Dockerfiles for Ubuntu 18.04, 20.04, 22.04, 24.04, 26.04 & MuJoCo
│   ├── docker-compose.yml
│   ├── Dockerfile.ubuntu18_melodic
│   ├── Dockerfile.ubuntu20_noetic
│   ├── Dockerfile.ubuntu22_humble
│   ├── Dockerfile.ubuntu24_jazzy
│   ├── Dockerfile.ubuntu26_ros2
│   └── Dockerfile.mujoco_rl
├── worlds/                          # Synthetic SLAM arena + real extruded Lab 505 & Room 404 maps
│   ├── hexapod_slam_lab.{world,sdf}          # 10 m x 10 m synthetic indoor SLAM arena
│   ├── lab_505_marik_center.{world,sdf}      # 1,238 2D-merged real wall blocks (445 KB)
│   └── room_404_hostel_shivaji.{world,sdf}   # 130 2D-merged real wall blocks (47 KB)
├── ros1_ws/src/                     # Complete ROS 1 Catkin workspace (Melodic & Noetic)
│   ├── hexapod_spider_description/  # Single source-of-truth URDF, Xacro, 69 STLs, RViz, PID yaml
│   ├── hexapod_gait_sim/            # Pure-sim Pentapod Wave, IMU stabilizer, governor, odometry
│   ├── hexapod_sim_launch/          # Full Gazebo Classic + RViz + simulated encoder launcher
│   └── hexapod_slam_sim/            # Real saved maps (.pgm/.yaml), 3D OctoMap (.bt), A* nav & RViz
│       ├── maps/                    # lab_505_marik_center & room_404_hostel_shivaji maps
│       ├── pointcloud/              # Matching 3D OctoMap binary trees (.bt)
│       ├── launch/lab505_autonomous_nav.launch
│       ├── rviz/lab505_autonomous_nav.rviz
│       └── scripts/                 # Pure-Python .bt/.pgm decoder, world gen, map pub & A* mission
├── ros2_ws/src/                     # Complete ROS 2 Colcon workspace (Humble/Jazzy/Kilted/Rolling)
│   ├── hexapod_ros2_description/    # gz_ros2_control Xacro, ros_gz_bridge, RViz2, SLAM Toolbox
│   └── hexapod_ros2_sim_control/    # rclpy bob-free IMU-stabilized Wave/Tripod + sim odometry
├── mujoco_rl/                       # Portable MuJoCo suite (100% relative paths!)
│   ├── hardware_params.py           # Exact kinematic, servo, encoder & thermal parameters
│   ├── build_mjcf.py                # Auto-generates field (4.50 kg) & CAD (3.22 kg) MJCFs
│   ├── encoder_sim.py               # TCA9548A + 6x ADS1115 (16-bit, 20 Hz, 125 µV/LSB) simulator
│   ├── sit_stand_controller.py      # Quintic S-curve Z-axis IK (90° perpendicular tibia!)
│   ├── hexapod_env.py               # Gymnasium RL env (74-dim obs, 18-dim action, Joule thermal loss)
│   ├── train_ppo.py                 # Parallel PPO trainer (SB3 + VecNormalize + TensorBoard)
│   ├── eval_policy.py               # 9-mode quantitative evaluator
│   ├── gestures_library.py          # 8 strictly CG-safe single-leg standing gestures
│   ├── seated_gestures_library.py   # 12 zero-load seated gestures on 11 landing spikes
│   ├── gestures_live.py             # Interactive 3D showcase + teleop + speed keys Z/X/C/V/B/N
│   ├── sit_gestures_live.py         # Interactive 12 seated gestures viewer
│   ├── sit_stand_live.py            # Sit/Stand Z-axis verifier
│   ├── record_hud_videos.py         # HD 1280x720 telemetry video generator
│   └── pretrained/omni_rev3_v2/     # Ready-to-run 1.5M-step PPO policy (~2.1 MB!)
├── isaac_sim/                       # NVIDIA Isaac Sim (4.x / 5.x / 2026) & Isaac Lab
│   ├── convert_urdf_to_usd.py       # URDF -> USD Articulation importer w/ RDS3115 MG drives
│   ├── run_isaac_sim.py             # Standalone runner (Wave/Tripod + IMU leveling + ROS 2 bridge)
│   ├── isaac_hexapod_cfg.py         # Isaac Lab ArticulationCfg for 4,096-env GPU RL
│   ├── configs/                     # RTX multiScan LiDAR profile & ROS 2 OmniGraph topic map
│   └── launch_isaac.sh              # Auto-detects Isaac Sim install path
└── scripts/                         # Universal auto-setup, env isolator & launcher scripts
    ├── setup_auto.sh                # Auto-detects Ubuntu 18.04–27.x (--install-deps | --check-only)
    ├── env_isolate.sh               # Clean switcher: ros1 | ros2 | mujoco | isaac | matlab | clean
    ├── setup_conda_noetic.sh        # Isolated Conda RoboStack ROS 1 Noetic installer
    ├── setup_mujoco_venv.sh         # Isolated uv/venv MuJoCo RL installer
    ├── setup_ros2_meshes.sh         # Symlinks URDF meshes into ros2_ws (zero Git duplication!)
    ├── launch_rviz.sh               # Auto-launches RViz 1 or RViz2
    ├── launch_gazebo.sh             # Auto-launches Gazebo Classic or Modern Gazebo
    ├── launch_slam.sh               # Auto-launches Gazebo Arena + SICK LiDAR + SLAM + RViz
    ├── launch_mujoco.sh             # Auto-builds MJCF & runs MuJoCo showcase / seated / RL
    └── launch_isaac.sh              # Launches NVIDIA Isaac Sim
```

> **Clean Repository Design:** Meshes (`22 MB`, `69` STLs) are stored **once** in `ros1_ws/src/hexapod_spider_description/meshes/` and shared cleanly by ROS 2 (`setup_ros2_meshes.sh`), MuJoCo (`hardware_params.py`), and Isaac Sim (`convert_urdf_to_usd.py`). All `build/`, `install/`, `devel/`, `log/`, `.venv/`, and generated `.xml`/`.usd` artifacts are properly excluded via `.gitignore`.

---

## Module 2 — Quick-Start Setup (Fresh Ubuntu, Docker, Conda, venv, MATLAB)

### Fresh Ubuntu to Running Sim Guide
Starting from a brand-new machine or freshly installed OS? Follow the complete step-by-step walkthrough (ISO/USB → BIOS/NVIDIA drivers → apt deps → Docker / Conda / `uv` / Isaac Sim / MATLAB → conflict fixes):
- **[`docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md`](docs/FRESH_UBUNTU_COMPLETE_SETUP_GUIDE.md)**

### Cross-Platform (WSL2, macOS, ARM64, Cloud) & `Makefile`
On **Windows 11 WSL2**, **macOS (Intel / M1–M4)**, **ARM64**, or **headless cloud GPUs**, see [`docs/CROSS_PLATFORM_AND_CLOUD_GUIDE.md`](docs/CROSS_PLATFORM_AND_CLOUD_GUIDE.md). Run one-word commands anywhere via [`Makefile`](Makefile):
```bash
make check         # audit OS, ROS, Docker, Conda, uv, GPU, Isaac Sim, MATLAB
make test          # run automated integrity, URDF/STL mesh, map, parity & kinematics tests
make setup-deps    # install deps, build detected ROS ws, and create isolated MuJoCo venv
make mujoco        # or: rviz | gazebo | slam | isaac | warehouse | army-extreme | matlab | docker-2027
```
Conda MuJoCo RL users can also run `conda env create -f mujoco_rl/environment.yml`.

### Clone First
```bash
git clone https://github.com/namanharshwal/HEXAPOD_SIMULATION_SICK_SLAM.git
cd HEXAPOD_SIMULATION_SICK_SLAM
bash scripts/setup_auto.sh --check-only   # audit OS, ROS distros, Docker, Conda, GPU, MATLAB
```

### Option A: One-Command Auto-Setup (Native Ubuntu 18.04–27.x)
Automatically detects your Ubuntu version (`18.04`–`26.04`/`27.x`), warns about conflicting Conda/ROS/venv sessions, optionally installs apt deps (`--install-deps`), links shared meshes, builds `catkin_make` or `colcon build`, creates the isolated MuJoCo venv, and generates both MJCF physics files:

```bash
bash scripts/setup_auto.sh --install-deps
```

Switch environments conflict-free (sets `ROS_DOMAIN_ID=42` for ROS 2 so other projects never cross-talk!) and launch:
```bash
source scripts/env_isolate.sh ros2     # or: ros1 | mujoco | isaac | matlab | clean
bash scripts/launch_rviz.sh            # RViz (ROS 1) or RViz2 (ROS 2)
bash scripts/launch_gazebo.sh          # Gazebo Classic or Modern Gazebo (ros_gz)
bash scripts/launch_slam.sh            # 10m×10m Indoor Arena + SICK LiDAR + SLAM Toolbox + RViz
bash scripts/launch_mujoco.sh          # MuJoCo 3D IMU-Stabilized Showcase
bash scripts/launch_isaac.sh           # NVIDIA Isaac Sim (4.x / 5.x / 2026)
```

### Option B: Docker Containers (Any Ubuntu / Any ROS / Any OS)
Run **any** ROS/ROS 2 generation cleanly with GUI forwarding — zero host pollution:

```bash
xhost +local:docker

# Pick your target environment:
docker compose -f docker/docker-compose.yml run --rm melodic     # Ubuntu 18.04 + ROS 1 Melodic + Gazebo 9
docker compose -f docker/docker-compose.yml run --rm noetic      # Ubuntu 20.04 + ROS 1 Noetic  + Gazebo 11
docker compose -f docker/docker-compose.yml run --rm humble      # Ubuntu 22.04 + ROS 2 Humble  + Gazebo Fortress
docker compose -f docker/docker-compose.yml run --rm jazzy       # Ubuntu 24.04 + ROS 2 Jazzy   + Gazebo Harmonic
docker compose -f docker/docker-compose.yml run --rm ros2_2026   # Ubuntu 26.04 + ROS 2 Lyrical Luth LTS
docker compose -f docker/docker-compose.yml run --rm ros2_2027   # ROS 2 Rolling (tracks Makoa May 2027!)
docker compose -f docker/docker-compose.yml run --rm mujoco      # Cross-platform MuJoCo RL (Python 3.11)
```

Override distros explicitly anytime:
```bash
ROS2_2026_DISTRO=kilted docker compose -f docker/docker-compose.yml build ros2_2026
ROS2_2027_DISTRO=makoa  docker compose -f docker/docker-compose.yml build ros2_2027  # after May 2027 release
```

Inside the container, launch immediately:
- **ROS 1 (`melodic` / `noetic`):** `roslaunch hexapod_slam_sim sick_slam_sim.launch`
- **ROS 2 (`humble` / `jazzy` / `ros2_2026` / `ros2_2027`):** `ros2 launch hexapod_ros2_description sick_slam_sim.launch.py`

### Option C: Isolated Conda RoboStack ROS 1 Noetic (on Ubuntu 22.04–26.04)
Prefer running ROS 1 Gazebo Classic 11 natively alongside host ROS 2 without Docker?
```bash
bash scripts/setup_conda_noetic.sh
source scripts/env_isolate.sh ros1 conda
cd ros1_ws && catkin_make
```
Our launcher scripts (`launch_rviz.sh`, `launch_gazebo.sh`, `launch_slam.sh`) and `env_isolate.sh` automatically unset conflicting ROS 2 variables (`ROS_DISTRO`, `AMENT_PREFIX_PATH`, `COLCON_PREFIX_PATH`, `PYTHONPATH`, `LD_LIBRARY_PATH`) and isolate `ROS_HOME` to `.ros/`.

### Option D: Standalone MuJoCo Physics & RL venv
No ROS needed at all! Works on Linux/macOS with Python 3.11 (`uv` recommended, falls back to standard `venv`):
```bash
bash scripts/setup_mujoco_venv.sh
bash scripts/launch_mujoco.sh showcase     # Full interactive showcase + teleop + IMU leveling
bash scripts/launch_mujoco.sh seated       # 12 zero-load seated gestures on 11 spikes
bash scripts/launch_mujoco.sh sit_stand    # Pure Z-axis sit <-> stand cycle verifier
bash scripts/launch_mujoco.sh rl           # Live 1.5M-step PPO policy viewer
bash scripts/launch_mujoco.sh eval         # 9-mode quantitative benchmark
```

### Option E: MATLAB & Simulink Suite (`matlab/`)
Ready-to-run MATLAB **R2021a–R2026b+** scripts with zero `libstdc++`/Conda clashes:
```bash
source scripts/env_isolate.sh matlab
matlab -desktop -sd "$PWD/matlab"
```
Includes [`hexapod_params.m`](matlab/hexapod_params.m), [`hexapod_kinematics_demo.m`](matlab/hexapod_kinematics_demo.m) (base MATLAB only), [`load_maps_and_astar_demo.m`](matlab/load_maps_and_astar_demo.m) (loads all saved `.pgm`/`.yaml` + `.ply` maps + optional A\*), [`load_hexapod_urdf.m`](matlab/load_hexapod_urdf.m) (Robotics System Toolbox / Simscape), and [`ros_bridge_example.m`](matlab/ros_bridge_example.m) (ROS 1 & ROS 2 Toolbox). See [`matlab/README.md`](matlab/README.md) for toolbox notes.

---

## Module 3 — Robot Anatomy, Frames, Masses & Actuator Specs

All simulators share the exact same **REV 3.0** physical constants (`mujoco_rl/hardware_params.py`):

| Specification | Value | Simulation Note |
| :--- | :--- | :--- |
| **Degrees of Freedom** | **18 DOF** (6 legs × 3 joints: `coxa`, `femur`, `tibia`) | Ordered `fl, ml, rl, fr, mr, rr` |
| **URDF Kinematic Tree** | `34` links (`base_footprint → base_link → ... → *_foot_link`) | `69` binary STL meshes (`22 MB`) |
| **Total Mass (CAD Mode)** | `3.222 kg` (`base_link` = `2.064 kg`) | Bare structure without payload |
| **Total Mass (Field Mode)** | **`4.500 kg`** | Includes simulated battery & dorsal LiDAR (`+1.278 kg`) |
| **Link Lengths (CAD REV 3.0)** | Coxa `34.0 mm` · Femur `89.4 mm` · Tibia `116.58 mm` | Ball center to ground: `32.5 mm` (`OD 65 mm`) |
| **Actuator Model** | `18× RDS3115 MG` class position servos | Stall torque **`1.471 N·m`** (`15 kg·cm`), speed `6.28 rad/s` |
| **Servo Stroke** | `16× 270°` (`±135°`) · `2× 180°` rear femurs (`rl`/`rr`) | Tibia `±135°` enables vertical-tibia sitting |
| **Coxa Joint Limit** | `±20.0°` (`±0.3491 rad`) | Collision-free CAD verified |
| **Foot Contact Model** | Analytic sphere `r = 32.5 mm`, **`μ = 1.8`** | Hollow rubber ball shoes (`kp = 250,000`, `kd = 15`) |
| **Base Landing Spikes** | **`11` coplanar conical tips** (`z_min = -81.90 mm`) | `6` outer (`r=2.3 mm`), `4` inner (`r=3.8 mm`), `1` center (`r=6.7 mm`) |
| **Nominal Standing Height** | **`186.9 mm`** (`base_link` above `Z = 0`) | `coxa = 0°`, `femur = +25°`, `tibia = +65°` (`0.00°` vertical tibia) |
| **LiDAR Frame (`lidar_link`)** | `z = +188.755 mm` above `base_link` | `360°`, `720` samples, `0.05–30 m`, `20 Hz` |
| **IMU Frame (`imu_link`)** | `z = +25.0 mm` above `base_link` | `100 Hz` accel + gyro + quaternion |

### Joint Sign Convention (REV 3.0 vs Legacy Delta-IK)
| Joint Type | Axis Sign Multiplier | Example (Stand) | Example (Sit) |
| :--- | :---: | :---: | :---: |
| `coxa` (`fl..rr_coxa_joint` ↔ `j_c1_*`) | `+1` | `0.0°` | `0.0°` |
| `femur` (`fl..rr_femur_joint` ↔ `j_thigh_*`) | `+1` | `+25.0°` | `-60.6°` |
| `tibia` (`fl..rr_tibia_joint` ↔ `j_tibia_*`) | **`-1`** | `+65.0°` (legacy `-65.0°`) | `+135.0°` (legacy `-135.0°`) |

---

## Module 4 — Kinematics, Perpendicular-Tibia Z-Axis IK & 11-Spike Contact Geometry

### 1. Perpendicular-Tibia Constraint (`femur + tibia = 90°`)
To move the chassis straight **up and down along the Z-axis** with **zero horizontal foot slip** and minimal lateral servo torque, enforce:

$$\theta_{\text{femur}} + \theta_{\text{tibia}} = 90^\circ$$

Given a desired chassis height $z \in [0.0859, 0.2123]\ \text{m}$:

$$\theta_{\text{femur}} = \arcsin\!\left(\frac{z - L_{\text{tibia,outer}}}{L_{\text{femur}}}\right), \qquad \theta_{\text{tibia}} = \frac{\pi}{2} - \theta_{\text{femur}}$$

where $L_{\text{femur}} = 0.08940\ \text{m}$ and $L_{\text{tibia,outer}} = 0.11658 + 0.03250 = 0.14908\ \text{m}$.

| Pose | Base `Z` | Coxa | Femur | Tibia | Tibia Tilt |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Upright Stand** | `186.9 mm` | `0.0°` | `+25.0°` | `+65.0°` | **`0.00°` (exact vertical)** |
| **Horizontal Mid** | `149.1 mm` | `0.0°` | `0.0°` | `+90.0°` | **`0.00°` (exact vertical)** |
| **Lowest Exact Vertical** | `85.9 mm` | `0.0°` | `-45.0°` | `+135.0°` | **`0.00°` (exact vertical)** |
| **CAD Nominal Spike Sit** | `81.9 mm` | `0.0°` | `-48.7°` | `+135.0°` | `3.55°` |
| **Margin-Calibrated Flush Sit** | `81.9 mm` | `0.0°` | **`-60.6°`** | **`+135.0°`** | `15.6°` (closes `15 mm` floor tolerance) |

### 2. Quintic Minimum-Jerk S-Curve Trajectory
All sit/stand transitions use a $C^2$-continuous quintic polynomial so velocity **and** acceleration start and end at exact zero — preventing gear shock:

$$s(p) = 10p^3 - 15p^4 + 6p^5, \qquad p \in [0, 1], \qquad s'(0)=s'(1)=s''(0)=s''(1)=0$$

### 3. Exact 11-Spike Contact Modeling (`base_bottom.STL`)
Inspection of the `2,955`-vertex `base_bottom.STL` mesh reveals **11 coplanar flat landing tips** at local `z = -0.08190 m`:
- **6 outer perimeter spikes** (`r = 2.3 mm`): `(±0.1071, ±0.0461)`, `(0.0000, ±0.0800)`
- **4 inner ring spikes** (`r = 3.8 mm`): `(±0.0505, ±0.0218)`
- **1 central column spike** (`r = 6.7 mm`): `(0.0000, 0.0000)`

In MuJoCo (`build_mjcf.py`), all 11 spikes carry analytic collision spheres (`z_center = -0.08190 + r`). In settled `SIT_HOLD`, MuJoCo achieves **`base_z = 81.897 mm`, `tilt = 0.0002°`, `ncon = 11` active contacts** (every spike between `-0.0026 mm` and `-0.0034 mm`).

---

## Module 5 — RViz & RViz2 Visualization

### ROS 1 (Ubuntu 18.04 Melodic / 20.04 Noetic / Conda Noetic)
```bash
bash scripts/launch_rviz.sh ros1
# or directly:
roslaunch hexapod_spider_description display.launch
```
Uses `Fixed Frame: base_footprint`, displays all 34 links, authentic 16-color CAD materials, TF axes, and `/scan` LaserScan overlay.

### ROS 2 (Ubuntu 22.04 Humble / 24.04 Jazzy / 26.04 Kilted, Lyrical, Rolling)
```bash
bash scripts/setup_ros2_meshes.sh   # one-time mesh symlink + URDF rewrite
bash scripts/launch_rviz.sh ros2
# or directly:
ros2 launch hexapod_ros2_description display_rviz2.launch.py
```

---

## Module 6 — Gazebo Classic (ROS 1) & Modern Gazebo `ros_gz` (ROS 2)

Both Gazebo stacks load the **exact same robot geometry**, high-friction `μ = 1.8` rubber ball shoes, `50 Hz` position controllers, `100 Hz` IMU, `20 Hz` `360°` LiDAR, and custom indoor SLAM arena (`worlds/hexapod_slam_lab.*`).

| Feature | Gazebo Classic (ROS 1) | Modern Gazebo (ROS 2) |
| :--- | :--- | :--- |
| **Gazebo Versions** | Gazebo 9 (18.04) / Gazebo 11 (20.04) | Fortress (22.04) / Harmonic (24.04) / Jetty (26.04) |
| **Control Plugin** | `libgazebo_ros_control.so` | `gz_ros2_control::GazeboSimROS2ControlPlugin` |
| **LiDAR Plugin** | `libgazebo_ros_laser.so` (`ray`) | Native `gpu_lidar` + `ros_gz_bridge` |
| **IMU Plugin** | `libgazebo_ros_imu_sensor.so` | Native `gz-sim-imu-system` + `ros_gz_bridge` |
| **Launch Command** | `bash scripts/launch_gazebo.sh ros1` | `bash scripts/launch_gazebo.sh ros2` |
| **Gait Node** | `imu_body_stabilizer.py` (`stabilized` / `legacy`) | `hexapod_imu_gait_node` (`rclpy`) |

---

## Module 7 — Simulated SICK MultiScan LiDAR & SLAM Toolbox Arena

The shared **10 m × 10 m** indoor SLAM arena (`worlds/hexapod_slam_lab.world` & `.sdf`) includes:
- Perimeter walls with interior room divider and doorway
- Asymmetric orange pillars (`pillar_nw`, `pillar_se`) to eliminate rotational symmetry during loop closure
- Rotated green crates (`box_ne`, `box_sw`) for crisp geometric scan-matching features

### Run Full SLAM Simulation
```bash
# Auto-selects ROS 1 or ROS 2!
bash scripts/launch_slam.sh
```

In a second terminal, drive the hexapod around the pillars with standard teleop keys:
```bash
# ROS 1:
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
# ROS 2:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Key | Motion | Key | Motion |
| :---: | :--- | :---: | :--- |
| `i` | Forward (`+X`) | `u` | Strafe Left (`+Y`) |
| `,` | Backward (`-X`) | `o` | Strafe Right (`-Y`) |
| `j` | Rotate Left (`+Yaw`) | `k` / `Space` | Smooth Stop |
| `l` | Rotate Right (`-Yaw`) | | |

### Save Your Map
```bash
# ROS 1:
rosrun map_server map_saver -f my_slam_map
# ROS 2:
ros2 run nav2_map_server map_saver_cli -f my_slam_map
```

> **Note on `sick_scan_xd`:** Rather than vendoring 67 MB of upstream C++ driver code, this simulation course emits native multiScan-class `/scan` (`720` beams, `360°`, `0.05–30 m`, `20 Hz`, `σ = 0.01 m` Gaussian noise) directly in Gazebo Classic, Modern Gazebo, and Isaac Sim (`isaac_sim/configs/rtx_sick_multiscan.json`).

### Real Saved Maps, 3D OctoMap Point Clouds & Autonomous A* Waypoint Navigation

The repository includes **two real-world indoor maps and matching 3D OctoMap point clouds** converted into fast, 2D-merged Gazebo Classic (`.world`) and Modern Gazebo (`.sdf`) worlds:

| Environment | 2D Map (`.pgm`/`.yaml`) | 3D OctoMap (`.bt`) | Occupied Voxels | Gazebo Walls (2D-Merged) |
| :--- | :--- | :--- | ---: | ---: |
| **Lab 505 Marik Center** | `377 × 500` @ `0.05 m` | `310 KB` (`lab_505_marik_center.bt`) | `122,849` (`Z = 0.22–1.98 m`) | `1,238` boxes (`445 KB`) |
| **Room 404 Hostel Shivaji** | `124 × 65` @ `0.05 m` | `37 KB` (`room_404_hostel_shivaji.bt`) | `24,891` | `130` boxes (`47 KB`) |

#### Zero-Dependency Architecture
No `map_server`, `octomap_server`, `amcl`, `move_base`, `PIL`, or `scipy` packages are required — everything runs on pure Python + NumPy:
- [`octomap_bt_decoder.py`](ros1_ws/src/hexapod_slam_sim/scripts/octomap_bt_decoder.py) — exact byte-level OctoMap `.bt` decoder + pure-NumPy binary/ASCII `.pgm` loader
- [`generate_world_from_map.py`](ros1_ws/src/hexapod_slam_sim/scripts/generate_world_from_map.py) — converts any `.pgm`/`.yaml` into greedy 2D-merged `.world` and `.sdf` 3D arenas
- [`map_and_pointcloud_publisher.py`](ros1_ws/src/hexapod_slam_sim/scripts/map_and_pointcloud_publisher.py) — publishes latched `/map`, RGB height-colored `/octomap_point_cloud_centers`, and static `map -> odom` TF
- [`autonomous_waypoint_mission.py`](ros1_ws/src/hexapod_slam_sim/scripts/autonomous_waypoint_mission.py) — 8-connected A* planner (`0.42 m` wall inflation), bob-free Pentapod Wave IK, exact `base_footprint -> base_link` (`0.188862 m`) height sync, 11-spike flush sit/stand, and waypoint gestures across Gazebo Classic + RViz

#### Launch the Autonomous Lab 505 Mission
```bash
# In a ROS 1 Noetic / Melodic shell (with hexapod_slam_sim in ROS_PACKAGE_PATH):
roslaunch hexapod_slam_sim lab505_autonomous_nav.launch nav_speed:=0.85

# Loop continuously:
roslaunch hexapod_slam_sim lab505_autonomous_nav.launch nav_speed:=0.85 loop:=true

# Optional: rebuild Gazebo worlds from any saved occupancy map:
python3 ros1_ws/src/hexapod_slam_sim/scripts/generate_world_from_map.py \
  --map-yaml ros1_ws/src/hexapod_slam_sim/maps/lab_505_marik_center.yaml \
  --out-world worlds/lab_505_marik_center.world \
  --out-sdf worlds/lab_505_marik_center.sdf
```

| Waypoint | Map `(X, Y)` | Wall Clearance | Autonomous Task (Real-Robot Data) |
| :--- | :---: | :---: | :--- |
| **`WP0_HOME`** | `(3.0, -1.5)` | `2.04 m` | Start seated flush on 11 spikes (`-60.6° / +135°`) → rise vertically (`0°` tibia) to `186.9 mm` |
| **`WP1_EAST`** | `(6.2, 3.5)` | `1.18 m` | Reception greeting — single-leg CG-safe **Right Paw Wave** |
| **`WP2_NORTH`** | `(4.5, 10.5)` | `1.19 m` | Sit flush → **Double Wave** + **Happy Clap** → stand vertically |
| **`WP3_WEST`** | `(1.6, 3.5)` | `1.56 m` | **Right Salute** + smooth **360° SICK LiDAR Scan** |
| **`WP0_HOME`** | `(3.0, -1.5)` | `2.04 m` | Autonomous return around central pillar → sit flush on 11 spikes (`MISSION COMPLETE`) |

> **Compatibility Tip (Conda Gazebo 11 on Ubuntu 22.04+):** On native Ubuntu 18.04/20.04 Gazebo, `libgazebo_ros_laser.so` publishes `/scan` directly. If Conda's `libgazebo_ros_laser.so` hits a `pthread_mutex_lock` abort, pass `simulate_scan:=true` to `lab505_autonomous_nav.launch` to activate its built-in vectorized 360-beam ray-cast `/scan` publisher directly against the real occupancy grid.

---

## Module 8 — MuJoCo Physics, Sensor Simulation & Electro-Thermal Model

`mujoco_rl/` provides blazing-fast `500 Hz` physics (`2 ms` step, `implicitfast` integrator, `Newton` elliptic friction cone solver) with:
- **Exact `build_mjcf.py` converter** reading `hexapod_spider_description.urdf` directly — zero manual XML drift!
- **`ADS1115EncoderSim` (`encoder_sim.py`):** Simulates `TCA9548A` (`0x70`) + `6× ADS1115` (`0x48`, `±4.096 V` FSR, `125 µV/LSB`, `20 Hz` zero-order hold, realistic bias/noise).
- **Electro-Thermal Joule Heat Model:** Tracks instantaneous resistive winding power across all 18 servos:

$$P_{\text{Joule}} = \sum_{i=1}^{18} \left(\frac{\tau_i}{K_t}\right)^2 R_a, \qquad K_t = 0.996\ \text{N}\!\cdot\!\text{m/A}, \quad R_a = 1.58\ \Omega$$

- **500 Hz Substep Interpolation:** Linearly interpolates actuator commands across all 10 physics substeps inside every `20 ms` control tick to eliminate stair-step jitter completely.

### Smoothness Engineering Results (Before → After)
| Phase | Unfiltered `MaxΔq/tick` | Smoothed `MaxΔq/tick` | Unfiltered Jerk `MaxΔ²q` | Smoothed Jerk `MaxΔ²q` | Improvement |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Walk (All 6 Directions) | `34.0°–36.6°` | **`1.49°`** | `34.0°–36.6°` | **`0.40°`** | **`91.6×` less jerk** |
| Stand Wave Reset | `11.46°` | **`1.38°`** | `12.92°` | **`0.34°`** | **`38.0×` less jerk** |
| Single-Leg Foot Taps | `1.96°` | **`1.49°`** | `2.61°` | **`0.27°`** | **`9.7×` less jerk** |
| Seated Hold (`11` Spikes) | — | **`0.00°`** | — | **`0.00°`** | `tilt = 0.0002°` |

---

## Module 9 — Locomotion Mastery: Bob-Free Wave, Tripod & Closed-Loop IMU Leveling

### Why Did the Top LiDAR Deck Wobble Originally?
Diagnostic profiling uncovered **3 exact causes**:
1. **Unintended `15 mm` rotation bobbing** (`z -= |vt| · |sweep| · 0.015` in legacy IK caused `ROT_L`/`ROT_R` to drop `186.1 → 170.9 mm` every step!).
2. **Half-sine foot-lift slams** (`sin(πp)` hits peak vertical velocity right at touchdown; replaced with C¹ raised-cosine `0.5·(1 - cos(2πp))` for **zero velocity slam**!).
3. **No closed-loop roll/pitch leveling** (`4.50 kg` top-heavy chassis tilted `2.2°–3.3°` over lifted legs).

### Closed-Loop IMU Active Body Leveling Law
For each leg $i$ with lever arm $(x_i, y_i)$ in `base_link`:

$$\Delta z_i = -\bigl(K_p \phi + K_d \dot{\phi} + K_i \!\int\!\phi\,dt\bigr)\, y_i \;+\; \bigl(K_p \theta + K_d \dot{\theta} + K_i \!\int\!\theta\,dt\bigr)\, x_i$$

$$\Delta q_{\text{femur},i} = \frac{\Delta z_i}{0.081}, \qquad \Delta q_{\text{tibia},i} = -\Delta q_{\text{femur},i} \quad (\text{keeps tibia } 90^\circ \text{ vertical!})$$

### Verified Multi-Speed Stability Table (`4.50 kg` Field Load, `1.471 N·m` Servos)

| Preset | Live Key | Gait | Cycle | Fwd Speed | Turn Speed | Strafe Speed | Worst Roll | Worst Pitch | Max Bob (`dz`) | Avg Heat |
| :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`ultra_calm`** | `Z` | Wave 5/6 | `2.80 s` | `4.5 cm/s` | `8.6°/s` | `2.3 cm/s` | **`0.49°`** | **`0.36°`** | **`1.7 mm`** | `5.6 W` |
| **`smooth`** *(default)* | `X` | Wave 5/6 | `2.00 s` | `7.2 cm/s` | `13.3°/s` | `3.5 cm/s` | **`0.73°`** | **`0.57°`** | **`2.7 mm`** | `6.1 W` |
| **`cruise`** | `C` | Wave 5/6 | `1.50 s` | `10.4 cm/s` | `18.3°/s` | `5.2 cm/s` | **`1.04°`** | **`1.15°`** | **`3.9 mm`** | `6.5 W` |
| **`brisk`** | `V` | Wave 5/6 | `1.20 s` | `13.6 cm/s` | `23.1°/s` | `6.5 cm/s` | **`0.54°`** | **`0.90°`** | **`3.8 mm`** | `7.1 W` |
| **`fast_tripod`** | `B` | Tripod 3/6 | `1.30 s` | **`14.4 cm/s`** | **`30.6°/s`** | **`8.5 cm/s`** | **`0.64°`** | **`1.24°`** | **`4.6 mm`** | **`6.6 W`** |
| **`turbo_tripod`** | `N` | Tripod 3/6 | `1.00 s` | **`18.3 cm/s`** | **`38.8°/s`** | **`10.8 cm/s`** | **`0.67°`** | **`1.22°`** | **`3.7 mm`** | **`7.5 W`** |

> **Key Robotics Lesson:** Under `10 Hz` rate-limited control loops (like UART-driven platforms), high `500 Hz` PID gains (`kp = 2.6`) over-correct by `100 ms` and oscillate (`9–12°`). Adding **`100 ms` cycle lookahead + phase-lag-safe gains (`kp=0.8, kd=0.03, ki=1.5`)** makes even **`turbo_tripod`** rock-steady (`0.67°` roll, `3.7 mm` bob)!

---

## Module 10 — Interactive Gestures (8 Single-Leg Standing + 12 Seated-Only)

### 8 CG-Safe Single-Leg Standing Gestures (`mujoco_rl/gestures_library.py`)
All 5 stance legs remain locked inside the fixed safe stand (`0°, +25°, +65°`, `Z = 186.9 mm`) with active IMU leveling — keeping the center of gravity strictly inside the 5-leg support polygon (`max_tilt ≤ 0.28°`, `min_stance = 5`):
`1` `wave_right_hand` · `2` `wave_left_hand` · `3` `salute_right` · `4` `happy_tippy_taps` · `5` `tap_right_foot` · `6` `tap_left_foot` · `7` `peek_rear_left` · `8` `peek_rear_right`

### 12 Zero-Load Seated-Only Gestures (`mujoco_rl/seated_gestures_library.py`)
Performed while resting squarely on all `11` landing spikes (`base_z = 81.9 mm`, **`0.00°` tilt across all 12/12!**):
`sit_wave_right` · `sit_wave_left` · `sit_double_wave` · `sit_clap_happy` · `sit_salute` · `sit_peekaboo` · `sit_drum_roll` · `sit_butterfly_stretch` · `sit_rear_wag` · `sit_sleepy_tuck` · `sit_dj_beats` · `sit_thankyou_bow`

Launch interactively:
```bash
bash scripts/launch_mujoco.sh seated
```

---

## Module 11 — Reinforcement Learning with PPO (Included 1.5M-Step Policy + Custom Training)

`mujoco_rl/hexapod_env.py` implements a **residual-IK PPO Gymnasium environment**:
- **Observation (`74` dims):** body gravity (`3`), gyro (`3`), linear velocity (`3`), command `[vx, vy, wz]` (`3`), simulated `20 Hz` ADS1115 joint positions (`18`), encoder velocities (`18`), previous action (`18`), foot touch forces (`6`), gait phase `[sin, cos]` (`2`).
- **Action (`18` dims):** bounded residual joint corrections around the Pentapod Wave Delta-IK baseline (`residual_scale = 0.14 rad`).
- **Reward terms:** exponential velocity tracking (`r_lin`, `r_ang`), upright posture penalty, target height penalty (`188.9 mm`), roll/pitch angular rate damping, **electro-thermal Joule heat penalty**, action smoothness, Pentapod stance bonus, and alive reward.
- **Domain randomization:** floor friction (`0.75–1.25×`), chassis payload (`3.22–4.75 kg`), actuator stiffness (`0.85–1.15×`), sensor noise, and periodic lateral pushes.

### Included Pretrained 1.5M-Step Policy (`mujoco_rl/pretrained/omni_rev3_v2/`)
- Training: `1,505,280` steps (`12` parallel envs, `ep_rew_mean: -18.2 → +919`, `eval/mean_reward: 1,302.6 ± 167.0`, `explained_var: 0.925`).
- Run live right away: `bash scripts/launch_mujoco.sh rl`
- Benchmark all 9 modes: `bash scripts/launch_mujoco.sh eval`
- Train your own policy:
```bash
bash scripts/launch_mujoco.sh train --timesteps 1000000 --n-envs 12 --run-name my_hexapod_ppo --residual-scale 0.14
tensorboard --logdir mujoco_rl/logs
```

---

## Module 12 — NVIDIA Isaac Sim (4.x / 5.x / 2026) & Isaac Lab Parallel GPU RL

The `isaac_sim/` directory brings the exact same 18-DOF REV 3.0 URDF into **NVIDIA Isaac Sim** with RTX ray-traced multiScan-class LiDAR and optional ROS 2 OmniGraph bridging:

```bash
# Auto-detect Isaac Sim (4.2, 4.5, 5.x, 2026), convert URDF -> USD, and launch!
bash scripts/launch_isaac.sh --mode walk --gait wave
bash scripts/launch_isaac.sh --mode walk --gait tripod --cycle-s 1.3
bash scripts/launch_isaac.sh --mode sit_stand
bash scripts/launch_isaac.sh --mode walk --enable-ros2    # streams /scan, /imu/data, /tf -> RViz2!

# REAL NVIDIA Digital Twin Warehouse (small_warehouse_digital_twin.usd) + Realistic Dock + Halo-Free Walking:
bash isaac_sim/hexapod_isaac_factory/launch_dtw_warehouse.sh

# Offline Procedural 3D Factory Autonomous Mapping (zero downloads!) + A* Waypoint Nav + Docking:
bash isaac_sim/hexapod_isaac_factory/launch_factory_live.sh
# Also saves factory_map.{pgm,yaml} + factory_pointcloud_3d.ply into isaac_sim/hexapod_isaac_factory/maps/!
```

See [`isaac_sim/hexapod_isaac_factory/README.md`](isaac_sim/hexapod_isaac_factory/README.md) for the standalone package (`pyproject.toml` + `package.xml`, factory layout, docking & gesture sequence).

For massively parallel GPU RL (`1,024–4,096` robots simultaneously), import `build_isaaclab_articulation_cfg()` from [`isaac_sim/isaac_hexapod_cfg.py`](isaac_sim/isaac_hexapod_cfg.py). See [`isaac_sim/README.md`](isaac_sim/README.md) for details.

---

## Module 13 — Hands-On Course Labs & Curriculum Exercises

| Lab | Topic | File | Estimated Time |
| :---: | :--- | :--- | :---: |
| **Lab 01** | Kinematics, Frames, URDF Inspection & `90°` Tibia IK | [`course/LAB_01_KINEMATICS_URDF.md`](course/LAB_01_KINEMATICS_URDF.md) | `45 min` |
| **Lab 02** | Gazebo Arena, Simulated SICK LiDAR & Indoor SLAM Toolbox | [`course/LAB_02_GAZEBO_RVIZ_SLAM.md`](course/LAB_02_GAZEBO_RVIZ_SLAM.md) | `60 min` |
| **Lab 03** | MuJoCo Contact Physics, Thermal Power, Gaits & PPO RL | [`course/LAB_03_MUJOCO_RL_THERMAL.md`](course/LAB_03_MUJOCO_RL_THERMAL.md) | `90 min` |
| **Lab 04** | NVIDIA Isaac Sim, RTX LiDAR, ROS 2 Bridge & Isaac Lab | [`course/LAB_04_ISAAC_SIM_LAB.md`](course/LAB_04_ISAAC_SIM_LAB.md) | `60 min` |

---

## Module 14 — Troubleshooting & Frequently Asked Questions

- **RViz / RViz2 shows `No transform from [xxx_link] to [base_footprint]`:** Ensure `robot_state_publisher` and either `joint_state_publisher_gui` or the gait node are running, and confirm `Global Options → Fixed Frame` is set to `base_footprint`.
- **Gazebo / RViz conflict with host ROS 2:** Never source both ROS 1 and ROS 2 in the same terminal. Use `scripts/launch_*.sh` (which auto-sanitizes env vars) or the Docker containers in `docker/`.
- **Conda RoboStack `gzserver` `pthread_mutex_lock` assertion on Gazebo 11.15.1:** Caused by an 8-byte `tbb::task_group` ABI shift between `tbb 2021.13` and `tbb 2022.x`. Use `docker/Dockerfile.ubuntu20_noetic` or compile `gazebo_ros_pkgs` against `tbb 2021.13` headers (`-isystem`).
- **Headless MuJoCo rendering errors (`GLFW` / `XDG_RUNTIME_DIR`):** Export `MUJOCO_GL=egl` (or `osmesa`) when running without a desktop display.
- **ROS 2 says `URDF/meshes not linked yet`:** Run `bash scripts/setup_ros2_meshes.sh` before `colcon build`.
- **MuJoCo viewer won't open on Wayland/X11:** Pass `DISPLAY=:0` or `:1` matching your desktop session (`echo $DISPLAY`).

---

## License, Copyright, Security & Educational Disclaimer

**Copyright (c) 2026 Naman Harshwal (ETHICAL ROBOTICS). All Rights Reserved.**

All original source code, scripts, URDF/Xacro/MJCF descriptions, CAD-derived meshes, maps, point clouds, pretrained RL weights, documentation, images, GIFs, audio tracks, and video recordings in this repository are protected under **[All Rights Reserved (`LICENSE`)](LICENSE)**. Unauthorized copying, modification, redistribution, or commercial use without prior written permission is strictly prohibited.

- **Ownership & Third-Party Attribution:** [`NOTICE`](NOTICE) · [`AUTHORS`](AUTHORS) · [`CITATION.cff`](CITATION.cff)
- **Security, Reporting & Integrity Manifest:** [`SECURITY.md`](SECURITY.md) · [`CHECKSUMS.sha256`](CHECKSUMS.sha256) (`sha256sum -c CHECKSUMS.sha256 --quiet`) · [`.github/CODEOWNERS`](.github/CODEOWNERS)
- **Dotfile Metadata:** `.copyright` and `.license` present at root and across content folders; SPDX headers embedded across original source/config files.
- **Educational & Simulation-Only Notice:** All robot models, parameters, sensors, and controllers are configured strictly for virtual experimentation inside RViz/RViz2, Gazebo, MuJoCo, NVIDIA Isaac Sim, and MATLAB. Third-party platforms and remote assets remain under their respective owners' licenses.
