# `hexapod_isaac_factory` — Standalone NVIDIA Isaac Sim 3D Factory Mapping & Autonomous Navigation Package

A self-contained, simulation-only **NVIDIA Isaac Sim (4.5 / 5.x / 2026)** package for the **18-DOF REV 3.0 Hexapod** featuring:

1. **Procedural 20 m × 16 m 3D Industrial Factory (`factory_world.py`)** — zero external downloads, fast RTX 4050 rendering:
   - Autonomous **Docking & Wireless Charging Station** at `(0.0, 0.0)` with glowing cyan rails & gantry arch
   - Two **3-tier industrial Pallet Racks** with stacked multi-elevation crates
   - Dual **Belt Conveyor Line** with cargo & control pedestal
   - **CNC Machining Cell** with tinted glass viewport & tool workbench
   - Central structural steel column, safety bollards, yellow walkway lanes, overhead trusses & east loading bay
2. **Real 3D SICK `multiScan136` RTX LiDAR (`SICK_multiScan136`)** — 10,800 rays/scan, `360°` azimuth, `-22.5°..+42.5°` elevation, `20 Hz` mounted at exact URDF `base_to_lidar_joint` (`+0.188755 m`).
3. **Live Autonomous Mapping & Point Cloud Formation (`mapping_and_planner.py`)**:
   - Real-time voxel-hashed **3D height-colored point cloud** rendered directly inside the Isaac Sim 3D viewport (`UsdGeom.Points`)
   - Real-time **2D Occupancy Grid (`0.10 m/px`)** shown inside an embedded translucent **`omni.ui` HUD + live mini-map**
   - Automatically exports `maps/factory_map.pgm`, `maps/factory_map.yaml`, and `maps/factory_pointcloud_3d.ply`
4. **Autonomous A* Waypoint Following & Real-Robot-Data Gestures (`hexapod_controller.py`, `run_factory_autonomy.py`)**:
   - **Phase 1 — Dock Boot:** Starts seated flush on all `11` base landing spikes (`-60.6° / +135°`), stands vertically (`0°` tibia, `186.9 mm`), performs initial `360°` scan
   - **Phase 2 — Auto Mapping:** Drives autonomous exploration loop around racks, CNC cell, conveyors, loading bay & central pillar, saving the factory map + 3D cloud
   - **Phase 3 — Auto A* Nav:** Plans inflated A* paths directly on the **just-built map** across `WP1_RACK_A` (Right Wave), `WP2_RACK_B` (Sit + Double Wave + Clap + Stand), `WP3_LOAD_BAY` (Salute + 360° 3D Scan), `WP4_CNC_CELL` (Inspection), and returns to **`DOCK_HOME`** to sit flush!

## Quick Start
```bash
# 1. REAL NVIDIA Digital Twin Warehouse (small_warehouse_digital_twin.usd) + Industrial Dock + Halo-Free Walking:
bash launch_dtw_warehouse.sh

# 2. Record 3-panel Autonomous Mapping (Isaac Sim + live orbiting 3D Point Cloud + live 2D Map):
bash launch_dtw_mapping_showcase.sh

# 3. Multi-Environment Autonomous Mapping + A* Nav (warehouse_forklifts | office | hospital):
bash launch_multi_env.sh --env warehouse_forklifts --nav-speed 1.15
bash launch_multi_env.sh --env office --nav-speed 1.15
bash launch_multi_env.sh --env hospital --nav-speed 1.15

# 4. Army Forest Grassy Terrain Recon (real NVIDIA trees/shrubs, undulating hills, slope-aware SLAM):
bash launch_army_forest.sh --nav-speed 1.05

# 5. EXTREME Army Off-Road Proving Ground (rock steps, moguls, ridge, rubble scree, ravine, PhysX foot solver):
bash launch_army_extreme.sh --nav-speed 1.05

# 6. Offline Procedural 20 m x 16 m Industrial Factory (zero downloads):
bash launch_factory_live.sh
```
Or from the separate workspace folder `/home/nammy/hexapod_isaac_factory_ws`:
```bash
bash /home/nammy/hexapod_isaac_factory_ws/launch_dtw_warehouse.sh
bash /home/nammy/hexapod_isaac_factory_ws/launch_factory_live.sh
```
