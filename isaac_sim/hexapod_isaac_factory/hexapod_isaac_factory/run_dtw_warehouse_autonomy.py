#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Realistic Autonomous Mapping, 3D Point Cloud Formation & A* Waypoint Navigation
inside NVIDIA Isaac Sim's REAL Digital Twin Warehouse (small_warehouse_digital_twin.usd).

Features:
  - Loads official NVIDIA small_warehouse_digital_twin.usd (real racks, AprilTags,
    HESAI & DGX crates, purple bins, wooden pallets, wire-mesh office cage & outlets)
  - Builds a realistic brushed-aluminum/gunmetal industrial Docking Station inside the
    SW bay (-3.80, -5.50) with flush rubber mat, caution border, copper inductive coil,
    spring-loaded gold contacts, charging console & subtle LED status strip
  - ZERO fake blue octagon halo & ZERO floating cartoon waypoint discs!
  - Physically matched 18-DOF Pentapod Wave gait (0.42 m/s, stride-locked 1.9 Hz leg cycle
    so feet lift & plant cleanly with zero ice-skating!), flush 11-spike sit (-60.6/+135 deg)
    & vertical perpendicular-tibia stand (0 deg tibia, 186.9 mm)
  - Synchronous 16-ch SICK multiScan136 PhysX ray-cast mapping (0% self-hit, 0% noise!)
  - Saves small_warehouse_map.{pgm,yaml} + small_warehouse_pointcloud_3d.ply
  - Plans & follows collision-free A* waypoints around the real warehouse rack + dock return!
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import subprocess
import sys
import time
import numpy as np

PKG_ROOT = Path(__file__).resolve().parent.parent
ISAAC_SIM_DIR = PKG_ROOT.parent
DEFAULT_HEXAPOD_USD = ISAAC_SIM_DIR / "assets" / "hexapod_rev3.usd"
DEFAULT_MAPS_DIR = PKG_ROOT / "maps"
DTW_WAREHOUSE_URL = (
    "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
    "Assets/Isaac/4.5/Isaac/Environments/Digital_Twin_Warehouse/small_warehouse_digital_twin.usd"
)

if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from hexapod_isaac_factory.hexapod_controller import (
    BASE_FOOTPRINT_TO_BASE_LINK_Z,
    BASE_SPIKE_HEIGHT_M,
    REV3_JOINTS,
    SIT_POSE_REV3,
    STAND_HEIGHT_M,
    STAND_POSE_REV3,
    bob_free_wave,
    gesture_salute_right,
    gesture_sit_clap,
    gesture_sit_double_wave,
    gesture_wave_right,
    quintic_scurve,
    sit_to_stand_pose,
    stand_to_sit_pose,
)
from hexapod_isaac_factory.mapping_and_planner import LiveFactoryMapper

# Real obstacle-free coordinates verified on /tmp/dtw_true_walls.png!
DOCK_XY = (-3.80, -5.50)
DOCK_YAW = 0.0  # facing East (+X) out of dock into South Staging Cross-Aisle

MAPPING_ROUTE = [
    DOCK_XY,
    (-2.85, -5.20),
    (-0.34, -5.20),
    (-0.34, -1.60),
    (-0.38, 1.38),
    (-2.85, 1.38),
    (-2.85, -2.00),
    (-2.85, -5.00),
    DOCK_XY,
]

MISSION_WAYPOINTS = [
    ("DOCK_HOME", DOCK_XY[0], DOCK_XY[1], "dock_start", "DOCK: Undock & 360° LiDAR Init"),
    ("WP1_STAGING", -0.34, -5.15, "wave_right", "WP1: South Cross-Aisle — Right Wave"),
    ("WP2_EAST_RACK", -0.38, 1.38, "sit_double_wave", "WP2: Security Gate — Sit + Wave + Clap"),
    ("WP3_NORTH_END", -2.85, 1.38, "salute_scan", "WP3: North Rack End — Salute + 360° Scan"),
    ("WP4_RACK_AISLE", -2.85, -2.00, "inspect_rack", "WP4: Main Rack Aisle — AprilTag Check"),
    ("DOCK_HOME", DOCK_XY[0], DOCK_XY[1], "dock_finish", "DOCK: Auto Return & Charge (11 Spikes)"),
]


def _yaw_to_quat_wxyz(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)], dtype=np.float32)


def _build_realistic_dock(stage, dock_xy: tuple[float, float], yaw: float = 0.0):
    """Realistic Boston Dynamics / MiR-style industrial robot charging dock at (dx, dy)."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

    root = "/World/DockingStation"
    dx, dy = dock_xy
    xform = UsdGeom.Xform.Define(stage, Sdf.Path(root))
    xf = UsdGeom.Xformable(xform)
    xf.AddTranslateOp().Set(Gf.Vec3d(dx, dy, 0.0))
    xf.AddRotateZOp().Set(math.degrees(yaw))

    def mat(name, col, rough=0.42, metal=0.65, em=None, ei=0.0):
        p = f"{root}/Mat/{name}"
        m = UsdShade.Material.Define(stage, Sdf.Path(p))
        s = UsdShade.Shader.Define(stage, Sdf.Path(f"{p}/S"))
        s.CreateIdAttr("UsdPreviewSurface")
        s.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col))
        s.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(rough))
        s.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metal))
        if em is not None:
            s.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(c * ei for c in em)))
        m.CreateSurfaceOutput().ConnectToSource(s.ConnectableAPI(), "surface")
        return m

    def box(name, pos, size, m, col=True):
        c = UsdGeom.Cube.Define(stage, Sdf.Path(f"{root}/{name}"))
        c.CreateSizeAttr(1.0)
        cxf = UsdGeom.Xformable(c)
        cxf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        cxf.AddScaleOp().Set(Gf.Vec3f(*size))
        UsdShade.MaterialBindingAPI(c).Bind(m)
        if col:
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())

    def cyl(name, pos, r, h, m):
        c = UsdGeom.Cylinder.Define(stage, Sdf.Path(f"{root}/{name}"))
        c.CreateRadiusAttr(float(r)); c.CreateHeightAttr(float(h)); c.CreateAxisAttr("Z")
        UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(*pos))
        UsdShade.MaterialBindingAPI(c).Bind(m)

    m_rubber = mat("Rubber", (0.10, 0.11, 0.12), rough=0.82, metal=0.05)
    m_alu = mat("BrushedAlu", (0.58, 0.61, 0.64), rough=0.34, metal=0.88)
    m_gun = mat("Gunmetal", (0.19, 0.21, 0.24), rough=0.38, metal=0.78)
    m_copper = mat("Copper", (0.76, 0.42, 0.22), rough=0.28, metal=0.92)
    m_gold = mat("Gold", (0.90, 0.72, 0.24), rough=0.22, metal=0.95)
    m_yel = mat("Caution", (0.86, 0.66, 0.08), rough=0.52, metal=0.10)
    m_led = mat("StatusLED", (0.15, 0.90, 0.55), rough=0.2, metal=0.0, em=(0.15, 0.90, 0.55), ei=2.2)
    m_scr = mat("Screen", (0.06, 0.16, 0.22), rough=0.15, metal=0.3, em=(0.12, 0.55, 0.78), ei=1.2)

    # Flush anti-slip industrial docking pad (Z top = 0.004 m — robot spikes sit cleanly!)
    box("pad_mat", (0.0, 0.0, 0.002), (0.96, 0.92, 0.004), m_rubber, col=False)
    # Recessed brushed aluminum trim borders + caution corner stripes
    box("trim_n", (-0.04, 0.47, 0.008), (0.92, 0.035, 0.016), m_yel, col=False)
    box("trim_s", (-0.04, -0.47, 0.008), (0.92, 0.035, 0.016), m_yel, col=False)
    box("trim_w", (-0.49, 0.0, 0.008), (0.035, 0.975, 0.016), m_gun, col=False)
    # Low-profile V-guide wheel/foot centering rails
    box("guide_n", (-0.12, 0.43, 0.025), (0.58, 0.03, 0.045), m_alu, col=True)
    box("guide_s", (-0.12, -0.43, 0.025), (0.58, 0.03, 0.045), m_alu, col=True)
    # Inductive wireless copper charging coil ring flush on pad center
    cyl("coil_outer", (0.02, 0.0, 0.0045), 0.16, 0.003, m_copper)
    cyl("coil_inner", (0.02, 0.0, 0.0052), 0.125, 0.003, m_rubber)
    # Twin rear spring-loaded gold charging contacts
    box("contact_base", (-0.44, 0.0, 0.06), (0.08, 0.28, 0.11), m_gun, col=True)
    cyl("pin_l", (-0.38, 0.075, 0.065), 0.014, 0.03, m_gold)
    cyl("pin_r", (-0.38, -0.075, 0.065), 0.014, 0.03, m_gold)
    # Sleek industrial charging console tower behind pad (X = -0.64)
    box("tower_base", (-0.64, 0.0, 0.04), (0.30, 0.56, 0.08), m_gun, col=True)
    box("tower_body", (-0.66, 0.0, 0.46), (0.24, 0.46, 0.78), m_alu, col=True)
    box("tower_cap", (-0.66, 0.0, 0.87), (0.26, 0.48, 0.045), m_gun, col=True)
    box("tower_side_l", (-0.66, 0.245, 0.46), (0.22, 0.03, 0.76), m_gun, col=True)
    box("tower_side_r", (-0.66, -0.245, 0.46), (0.22, 0.03, 0.76), m_gun, col=True)
    # Status LED strip + subtle diagnostic display screen on front face
    box("status_led", (-0.535, 0.0, 0.81), (0.012, 0.34, 0.022), m_led, col=False)
    box("screen_bezel", (-0.538, 0.0, 0.62), (0.018, 0.28, 0.19), m_gun, col=False)
    box("screen_glow", (-0.527, 0.0, 0.62), (0.008, 0.24, 0.15), m_scr, col=False)
    # Small side vent grille strips
    for i, vz in enumerate((0.20, 0.26, 0.32)):
        box(f"vent_{i}", (-0.536, 0.0, vz), (0.010, 0.26, 0.016), m_gun, col=False)
    return root


def _create_hud(ui_mod, mapper: LiveFactoryMapper):
    win = ui_mod.Window(
        "Hexapod Digital Twin Warehouse — Live Telemetry",
        width=312, height=372, position_x=16, position_y=16,
        flags=ui_mod.WINDOW_FLAGS_NO_RESIZE | ui_mod.WINDOW_FLAGS_NO_SCROLLBAR,
    )
    img_provider = ui_mod.ByteImageProvider()
    w, h = mapper.W, mapper.H
    buf = np.zeros((h, w, 4), dtype=np.uint8)
    buf[:, :, 3] = 255
    try:
        img_provider.set_bytes_data(buf.ravel().tolist(), [w, h])
    except Exception:
        img_provider = None

    labels = {}
    with win.frame:
        with ui_mod.VStack(spacing=5, style={"margin": 8}):
            labels["phase"] = ui_mod.Label("PHASE 1: DOCK BOOT", style={"font_size": 14, "color": 0xFFFFE37D})
            labels["task"] = ui_mod.Label("Initializing warehouse...", word_wrap=True, style={"font_size": 11, "color": 0xFFDCEDF8})
            ui_mod.Separator(height=4)
            labels["metrics"] = ui_mod.Label("3D Voxels: 0  |  Map: 0.0%", style={"font_size": 11, "color": 0xFFB2FF6E})
            labels["pose"] = ui_mod.Label("Pose: (-3.80, -5.50) m  |  Yaw: 0°", style={"font_size": 11, "color": 0xFFC7D5E8})
            labels["joints"] = ui_mod.Label("Z_base: 81.9 mm  |  Tibia: +135.0°", style={"font_size": 11, "color": 0xFFC7D5E8})
            ui_mod.Label("Live 2D SLAM Map (0.06 m/px)", style={"font_size": 10, "color": 0xFF9FB4CC})
            if img_provider is not None:
                ui_mod.ImageWithProvider(img_provider, width=292, height=224)
    return win, img_provider, labels


def _update_minimap(img_provider, mapper: LiveFactoryMapper, robot_xy, trail_pts, path_pts):
    if img_provider is None:
        return
    H, W = mapper.H, mapper.W
    rgb = np.full((H, W, 4), (24, 30, 40, 255), dtype=np.uint8)
    rgb[mapper.occ_grid == 0] = (54, 70, 90, 255)
    rgb[mapper.occ_grid == 100] = (140, 235, 255, 255)
    for x, y in path_pts:
        r, c = mapper.w2rc(x, y)
        rgb[max(0, r - 1):min(H, r + 2), max(0, c - 1):min(W, c + 2)] = (0, 215, 255, 255)
    for x, y in trail_pts[::2]:
        r, c = mapper.w2rc(x, y)
        rgb[max(0, r - 1):min(H, r + 2), max(0, c - 1):min(W, c + 2)] = (255, 190, 0, 255)
    dr, dc = mapper.w2rc(*DOCK_XY)
    rgb[max(0, dr - 3):min(H, dr + 4), max(0, dc - 3):min(W, dc + 4)] = (255, 70, 210, 255)
    rr, rc = mapper.w2rc(*robot_xy)
    rgb[max(0, rr - 3):min(H, rr + 4), max(0, rc - 3):min(W, rc + 4)] = (50, 255, 120, 255)
    try:
        img_provider.set_bytes_data(rgb.ravel().tolist(), [W, H])
    except Exception:
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hexapod-usd", default=str(DEFAULT_HEXAPOD_USD))
    ap.add_argument("--warehouse-url", default=DTW_WAREHOUSE_URL)
    ap.add_argument("--maps-dir", default=str(DEFAULT_MAPS_DIR))
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--nav-speed", type=float, default=0.42, help="Realistic matched walking speed (m/s)")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--record-mp4", default="")
    ap.add_argument("--preview-png", default="")
    ap.add_argument("--topdown-png", default="")
    ap.add_argument("--auto-exit-after-s", type=float, default=0.0)
    args = ap.parse_args()

    from isaacsim import SimulationApp
    sim_app = SimulationApp({
        "headless": args.headless,
        "width": args.width,
        "height": args.height,
        "renderer": "RaytracedLighting",
        "anti_aliasing": 1,
    })

    import carb
    import omni.kit.commands
    import omni.physx
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf, Sdf, UsdGeom, UsdLux
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation as Articulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.viewports import set_camera_view

    if not Path(args.hexapod_usd).exists():
        print(f"[dtw] ERROR: {args.hexapod_usd} not found. Run convert_urdf_to_usd.py first!", flush=True)
        sim_app.close()
        return

    # 1. Load REAL NVIDIA Isaac Sim Digital Twin Warehouse (small_warehouse_digital_twin.usd)!
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 30.0)
    stage = omni.usd.get_context().get_stage()
    print(f"[dtw] Loading REAL Digital Twin Warehouse: {args.warehouse_url}", flush=True)
    add_reference_to_stage(usd_path=args.warehouse_url, prim_path="/World/Warehouse")
    for _ in range(15):
        sim_app.update()

    # Subtle realistic overhead industrial bay fill lighting (keeps genuine shadows & PBR textures!)
    for i, (lx, ly) in enumerate([(-3.2, -4.2), (-3.2, 0.2), (-0.4, -2.0), (-0.8, 1.5)]):
        rl = UsdLux.RectLight.Define(stage, Sdf.Path(f"/World/WarehouseFill_{i}"))
        rl.CreateWidthAttr(2.4); rl.CreateHeightAttr(1.4); rl.CreateIntensityAttr(2900.0)
        rl.CreateColorAttr(Gf.Vec3f(0.98, 0.99, 1.0))
        UsdGeom.Xformable(rl).AddTranslateOp().Set(Gf.Vec3d(lx, ly, 3.85))

    # 2. Place realistic industrial Docking Station flush in the SW staging bay!
    _build_realistic_dock(stage, DOCK_XY, yaw=DOCK_YAW)

    # 3. Spawn real 18-DOF REV 3.0 Hexapod — NO blue octagon halo, NO fake waypoint discs!
    add_reference_to_stage(usd_path=args.hexapod_usd, prim_path="/World/Hexapod")
    robot = world.scene.add(Articulation(prim_path="/World/Hexapod", name="hexapod_rev3"))

    # 4. Mount real SICK_multiScan136 RTX LiDAR prim on /World/Hexapod/base_link
    lidar_parent = "/World/Hexapod/base_link"
    if not stage.GetPrimAtPath(lidar_parent).IsValid():
        for prim in stage.Traverse():
            if prim.GetName() == "base_link" and str(prim.GetPath()).startswith("/World/Hexapod"):
                lidar_parent = str(prim.GetPath())
                break
    omni.kit.commands.execute(
        "IsaacSensorCreateRtxLidar",
        path="/sick_multiscan136",
        parent=lidar_parent,
        config="SICK_multiScan136",
        translation=(0.0, 0.0, 0.188755),
        orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0),
    )

    # Subtle height-colored 3D point cloud (fine 2.4 cm architectural laser dots!)
    pc_prim = UsdGeom.Points.Define(stage, Sdf.Path("/World/LivePointCloud3D"))
    pc_prim.CreateWidthsAttr([0.024])
    pc_prim.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    pc_color_pv = pc_prim.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)

    physx_query = omni.physx.get_physx_scene_query_interface()
    ms_elev = np.deg2rad(np.linspace(-22.5, 42.5, 16, dtype=np.float32))
    ms_azim = np.linspace(-math.pi, math.pi, 96, endpoint=False, dtype=np.float32)

    world.reset()
    for _ in range(6):
        world.step(render=True)

    # Optional GPU viewport video recorder
    ff_proc = rgb_annot = cv2_mod = None
    rec_w, rec_h = args.width, args.height + 72
    if args.record_mp4:
        import cv2 as _cv2
        cv2_mod = _cv2
        Path(args.record_mp4).parent.mkdir(parents=True, exist_ok=True)
        cam_rp = rep.create.render_product("/OmniverseKit_Persp", [args.width, args.height], name="DTWRecRP")
        rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb_annot.attach([cam_rp])
        ff_proc = subprocess.Popen(
            [
                "/usr/bin/ffmpeg", "-y",
                "-f", "rawvideo", "-pix_fmt", "bgr24",
                "-s", f"{rec_w}x{rec_h}", "-r", "15", "-i", "-",
                "-c:v", "libx264", "-preset", "veryfast", "-crf", "27",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                args.record_mp4,
            ],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

    cam_prim = stage.GetPrimAtPath("/OmniverseKit_Persp")
    if cam_prim.IsValid():
        UsdGeom.Camera(cam_prim).CreateFocalLengthAttr(17.5)

    dof_names = list(robot.dof_names or [])
    dof_idx = {n: i for i, n in enumerate(dof_names)}
    has_base_fp = any(p.GetName() == "base_footprint" for p in stage.Traverse() if str(p.GetPath()).startswith("/World/Hexapod"))
    fp_offset = BASE_FOOTPRINT_TO_BASE_LINK_Z if has_base_fp else 0.0
    print(f"[dtw] Hexapod ready ({len(dof_names)} DOFs, fp_offset={fp_offset:.4f}m)", flush=True)

    # Exact mapper matching small_warehouse_digital_twin main hall: X=[-6.4, 0.9], Y=[-7.0, 2.7]
    mapper = LiveFactoryMapper(xmin=-6.4, xmax=0.9, ymin=-7.0, ymax=2.7, res_2d=0.06, voxel_3d=0.12, max_display_pts=10000)

    hud_win = hud_img = hud_labels = None
    if not args.headless:
        try:
            import omni.ui as ui
            hud_win, hud_img, hud_labels = _create_hud(ui, mapper)
        except Exception as e:
            print(f"[dtw] HUD skipped ({e})", flush=True)

    # Initial docked seated-flush state (Z_base = 81.9 mm, 11 spikes on dock mat!)
    x, y, z_base, yaw = DOCK_XY[0], DOCK_XY[1], BASE_SPIKE_HEIGHT_M, DOCK_YAW
    q_cur = SIT_POSE_REV3.copy()
    cycle = 0.0
    dt = 1.0 / 30.0
    frame = 0
    rec_frames = 0
    closed_ff = False
    preview_saved = False
    scan_logged = False
    last_scan_pos = (-999.0, -999.0, -999.0)
    trail_pts = []
    planned_pts = []
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Seated flush at Charging Dock (11 spikes)"

    cam_eye = np.array([-2.2, -6.1, 1.45], dtype=np.float64)
    cam_tgt = np.array([-3.8, -5.5, 0.28], dtype=np.float64)

    def apply_robot_state(rx, ry, rz_base, ryaw, q18):
        z_root = rz_base - fp_offset
        robot.set_world_pose(position=np.array([rx, ry, z_root], dtype=np.float32), orientation=_yaw_to_quat_wxyz(ryaw))
        full_q = np.zeros(len(dof_names), dtype=np.float32)
        for jname, val in zip(REV3_JOINTS, q18):
            if jname in dof_idx:
                full_q[dof_idx[jname]] = float(val)
        robot.set_joint_positions(full_q)
        robot.set_joint_velocities(np.zeros(len(dof_names), dtype=np.float32))

    def _compute_clear_camera(rx, ry):
        """Stay strictly inside the real warehouse walls & aisles with zero wall/rack occlusion!"""
        if ry < -4.2:
            # South cross-aisle: shoot cleanly along the open south corridor
            ex = -5.2 if rx > -2.5 else rx + 1.85
            ey = -5.95
            ez = 1.38
        elif rx > -1.3:
            # East rack aisle (X in [-0.9, +0.3]): shoot cleanly down the corridor!
            ex = -0.25
            ey = max(-6.1, min(1.85, ry - 2.35 if ry > -2.0 else ry + 2.35))
            ez = 1.38
        elif ry > 0.7:
            # North aisle by security cage: shoot cleanly across toward robot + cage
            ex = -4.9 if rx > -2.5 else rx + 2.1
            ey = 1.55
            ez = 1.40
        else:
            # Main rack aisle (X in [-3.4, -2.3]): look straight down aisle w/ AprilTag & bins!
            ex = -2.85
            ey = max(-5.8, min(1.8, ry - 2.35 if ry > -2.0 else ry + 2.35))
            ez = 1.38
        return np.array([ex, ey, ez], dtype=np.float64), np.array([rx, ry, 0.24], dtype=np.float64)

    def _take_clean_scan():
        nonlocal scan_logged, last_scan_pos
        ox, oy, oz = float(x), float(y), float(z_base + 0.188755)
        hits = []
        for el in ms_elev:
            ce, se = float(math.cos(el)), float(math.sin(el))
            for az in ms_azim:
                a = float(yaw + az)
                dx, dy, dz = ce * math.cos(a), ce * math.sin(a), se
                r_orig = carb.Float3(ox + 0.44 * dx, oy + 0.44 * dy, oz + 0.44 * dz)
                h = physx_query.raycast_closest(r_orig, carb.Float3(dx, dy, dz), 14.0)
                if h.get("hit"):
                    cp = str(h.get("collision", ""))
                    if cp.startswith("/World/Hexapod") or cp.startswith("/World/DockingStation"):
                        continue
                    pos = h["position"]
                    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
                    if 0.08 <= pz <= 3.60 and -6.2 <= px <= 0.7 and -6.8 <= py <= 2.5:
                        hits.append((px, py, pz))
        if hits:
            pts_w = np.array(hits, dtype=np.float32)
            if not scan_logged:
                print(
                    f"[dtw] CLEAN 16-CH MULTISCAN136! n={len(pts_w)} "
                    f"X=[{pts_w[:,0].min():.2f},{pts_w[:,0].max():.2f}] "
                    f"Y=[{pts_w[:,1].min():.2f},{pts_w[:,1].max():.2f}] "
                    f"Z=[{pts_w[:,2].min():.2f},{pts_w[:,2].max():.2f}]",
                    flush=True,
                )
                scan_logged = True
            mapper.integrate_scan(pts_w, (ox, oy))
        last_scan_pos = (x, y, yaw)
        if mapper.dirty:
            pts, cols = mapper.get_display_cloud(z_min=0.18, z_max=2.90)
            if len(pts) > 0:
                pc_prim.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
                pc_color_pv.Set([Gf.Vec3f(float(c[0]), float(c[1]), float(c[2])) for c in cols])
            mapper.dirty = False

    def _compose_hud_frame(rgba: np.ndarray) -> np.ndarray:
        bgr = cv2_mod.cvtColor(rgba[:, :, :3], cv2_mod.COLOR_RGB2BGR)
        canvas = np.full((rec_h, rec_w, 3), (13, 19, 28), dtype=np.uint8)
        canvas[42:42 + args.height, :args.width] = bgr
        cv2_mod.putText(
            canvas,
            "NVIDIA ISAAC SIM 4.5  |  Digital Twin Warehouse (small_warehouse_digital_twin)  |  Hexapod REV 3.0",
            (18, 28), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.56, (255, 227, 125), 2, cv2_mod.LINE_AA,
        )
        cv2_mod.putText(
            canvas,
            "Real Warehouse USD  |  Custom Industrial Charging Dock  |  16-ch SICK multiScan136 Mapping  |  Realistic Stride-Matched Gait  |  A* Docking Return",
            (18, rec_h - 10), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.43, (220, 200, 184), 1, cv2_mod.LINE_AA,
        )
        # Compact translucent HUD card (top-left)
        ox, oy, ow, oh = 14, 54, 286, 330
        roi = canvas[oy:oy + oh, ox:ox + ow]
        ov = roi.copy()
        cv2_mod.rectangle(ov, (0, 0), (ow, oh), (16, 22, 32), -1)
        cv2_mod.addWeighted(ov, 0.80, roi, 0.20, 0, roi)
        cv2_mod.rectangle(canvas, (ox, oy), (ox + ow, oy + oh), (110, 215, 255), 1)
        cv2_mod.putText(canvas, phase_str, (ox + 10, oy + 24), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.54, (125, 227, 255), 2, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, task_str[:38], (ox + 10, oy + 45), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.37, (240, 240, 240), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, f"3D Voxels: {len(mapper.voxels):,} | Map: {mapper.coverage_pct():.1f}%", (ox + 10, oy + 66), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.40, (110, 255, 178), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, f"Pose: ({x:.2f}, {y:.2f}) m | Yaw: {math.degrees(yaw) % 360:.0f} deg", (ox + 10, oy + 85), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.37, (220, 210, 200), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, f"Z_base: {z_base*1000:.1f} mm | Tibia: {math.degrees(q_cur[2]):+.1f} deg", (ox + 10, oy + 104), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.37, (220, 210, 200), 1, cv2_mod.LINE_AA)

        H, W = mapper.H, mapper.W
        mm = np.full((H, W, 3), (38, 30, 24), dtype=np.uint8)
        mm[mapper.occ_grid == 0] = (90, 72, 54)
        mm[mapper.occ_grid == 100] = (255, 232, 120)
        for px, py in planned_pts:
            r, c = mapper.w2rc(px, py)
            mm[max(0, r - 1):min(H, r + 2), max(0, c - 1):min(W, c + 2)] = (255, 215, 0)
        for px, py in trail_pts[::2]:
            r, c = mapper.w2rc(px, py)
            mm[max(0, r - 1):min(H, r + 2), max(0, c - 1):min(W, c + 2)] = (0, 190, 255)
        dr, dc = mapper.w2rc(*DOCK_XY)
        mm[max(0, dr - 3):min(H, dr + 4), max(0, dc - 3):min(W, dc + 4)] = (210, 70, 255)
        rr, rc = mapper.w2rc(x, y)
        mm[max(0, rr - 3):min(H, rr + 4), max(0, rc - 3):min(W, rc + 4)] = (120, 255, 50)
        mm_rs = cv2_mod.resize(mm, (264, 204), interpolation=cv2_mod.INTER_NEAREST)
        canvas[oy + 114:oy + 318, ox + 11:ox + 275] = mm_rs
        cv2_mod.rectangle(canvas, (ox + 11, oy + 114), (ox + 275, oy + 318), (110, 140, 170), 1)
        return canvas

    def tick(steps=1, record_trail=False):
        nonlocal frame, rec_frames, preview_saved, cam_eye, cam_tgt
        for _ in range(steps):
            if not sim_app.is_running():
                return False
            apply_robot_state(x, y, z_base, yaw, q_cur)
            if record_trail and (frame % 4 == 0):
                trail_pts.append((x, y))
                if len(trail_pts) > 900:
                    del trail_pts[0]
            frame += 1
            # Smooth aisle-aware interior camera (stays cleanly inside the real warehouse walls!)
            ge, gt = _compute_clear_camera(x, y)
            cam_eye = cam_eye + 0.08 * (ge - cam_eye)
            cam_tgt = cam_tgt + 0.14 * (gt - cam_tgt)
            set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
            world.step(render=True)
            moved = math.hypot(x - last_scan_pos[0], y - last_scan_pos[1])
            turned = abs(((yaw - last_scan_pos[2] + math.pi) % (2.0 * math.pi)) - math.pi)
            if ("MISSION COMPLETE" not in phase_str) and (moved >= 0.70 or turned >= 0.45):
                _take_clean_scan()
            if hud_labels is not None and (frame % 6 == 0):
                hud_labels["phase"].text = phase_str
                hud_labels["task"].text = task_str
                hud_labels["metrics"].text = f"3D Voxels: {len(mapper.voxels):,}  |  Map: {mapper.coverage_pct():.1f}%"
                hud_labels["pose"].text = f"Pose: ({x:.2f}, {y:.2f}) m  |  Yaw: {math.degrees(yaw) % 360:.0f}°"
                hud_labels["joints"].text = f"Z_base: {z_base*1000:.1f} mm  |  Tibia: {math.degrees(q_cur[2]):+.1f}°"
                _update_minimap(hud_img, mapper, (x, y), trail_pts, planned_pts)
            # Capture every 3rd sim frame at 15 fps -> natural brisk stepping pace, compact MP4!
            if ff_proc is not None and (not closed_ff) and rgb_annot is not None and (frame % 3 == 0):
                try:
                    rgba = rgb_annot.get_data()
                    if rgba is not None and rgba.ndim == 3 and rgba.shape[0] == args.height:
                        hb = _compose_hud_frame(np.asarray(rgba))
                        ff_proc.stdin.write(hb.tobytes())
                        rec_frames += 1
                        if args.preview_png and (not preview_saved) and ("PHASE 3" in phase_str) and (x > -3.2) and (y > -2.5):
                            cv2_mod.imwrite(args.preview_png, hb)
                            preview_saved = True
                            print(f"[dtw] Saved preview -> {args.preview_png}", flush=True)
                except Exception as e:
                    print(f"[dtw] Record warn: {e}", flush=True)
        return True

    def drive_pose_seq(dur_s: float, fn):
        nonlocal q_cur, z_base
        n = max(1, int(round(dur_s / dt)))
        for k in range(n):
            q_cur, z_base = fn(k / float(max(1, n - 1)), k * dt)
            if not tick(1):
                return False
        return True

    def drive_along(pts_xy, speed_m_s: float):
        """Realistic stride-matched 5/6 Pentapod Wave walking — feet visibly step & plant!"""
        nonlocal x, y, z_base, yaw, q_cur, cycle
        # Match leg cycle rate to forward speed (~0.24 m per full wave cycle) -> zero sliding!
        cycle_hz = max(1.0, min(2.4, speed_m_s / 0.22))
        idx = 1
        while idx < len(pts_xy) and sim_app.is_running():
            tx, ty = pts_xy[idx]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist < 0.14:
                idx += 1
                continue
            tyaw = math.atan2(dy, dx)
            err = ((tyaw - yaw + math.pi) % (2.0 * math.pi)) - math.pi
            max_dy = 1.6 * dt
            yaw += max(-max_dy, min(max_dy, err))
            if abs(err) < 0.55:
                step = min(dist, speed_m_s * dt)
                x += math.cos(yaw) * step
                y += math.sin(yaw) * step
            z_base = STAND_HEIGHT_M
            cycle = (cycle + dt * cycle_hz) % 1.0
            q_cur = bob_free_wave(1.0 if abs(err) < 0.55 else 0.0, 0.0, max(-1.0, min(1.0, err * 1.4)), cycle, swing_h=0.044)
            if not tick(1, record_trail=True):
                return False
        return True

    def spin_360(dur_s: float = 3.6):
        nonlocal yaw, q_cur, cycle
        y0 = yaw
        n = max(1, int(round(dur_s / dt)))
        for k in range(n):
            p = quintic_scurve(k / float(max(1, n - 1)))
            yaw = y0 + 2.0 * math.pi * p
            cycle = (cycle + dt * 1.6) % 1.0
            q_cur = bob_free_wave(0.0, 0.0, 1.0, cycle, swing_h=0.040)
            if not tick(1):
                return False
        return True

    # Initialize camera pose right at Docking Station before Phase 1!
    apply_robot_state(x, y, z_base, yaw, q_cur)
    set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
    for _ in range(8):
        world.step(render=True)

    t0 = time.time()
    print("[dtw] === PHASE 1: DOCK BOOT & 360° SCAN ===", flush=True)
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Seated flush at Charging Dock -> Stand (0° tibia)"
    drive_pose_seq(1.8, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))
    drive_pose_seq(2.6, lambda p, t: sit_to_stand_pose(p))
    spin_360(3.4)

    print("[dtw] === PHASE 2: AUTONOMOUS MAPPING LOOP ===", flush=True)
    phase_str = "PHASE 2: AUTO MAPPING"
    task_str = "Mapping real warehouse racks, bins & AprilTags..."
    planned_pts = list(MAPPING_ROUTE)
    drive_along(MAPPING_ROUTE, speed_m_s=args.nav_speed)
    pgm_p, yaml_p, ply_p = _save_named(mapper, args.maps_dir)
    print(f"[dtw] SAVED MAP: {pgm_p}, {ply_p} ({len(mapper.voxels):,} voxels, {mapper.coverage_pct():.1f}% cov)", flush=True)
    task_str = f"Map saved! {len(mapper.voxels):,} 3D voxels"
    tick(12)

    print("[dtw] === PHASE 3: AUTONOMOUS A* WAYPOINT FOLLOWING ===", flush=True)
    phase_str = "PHASE 3: AUTO A* NAV"
    trail_pts.clear()
    astar_legs = []
    full_astar = []
    for i in range(len(MISSION_WAYPOINTS) - 1):
        p0 = (MISSION_WAYPOINTS[i][1], MISSION_WAYPOINTS[i][2])
        p1 = (MISSION_WAYPOINTS[i + 1][1], MISSION_WAYPOINTS[i + 1][2])
        seg = mapper.plan_astar(p0, p1, inflate_m=0.38, step_stride=2)
        astar_legs.append(seg)
        full_astar.extend(seg)
    planned_pts = full_astar

    for i, seg in enumerate(astar_legs):
        if not sim_app.is_running():
            break
        wname, wx, wy, task_id, desc = MISSION_WAYPOINTS[i + 1]
        task_str = f"A* -> {wname} ({wx:.1f}, {wy:.1f})"
        print(f"[dtw] Navigating A* -> {wname}", flush=True)
        drive_along(seg, speed_m_s=args.nav_speed)
        task_str = desc
        print(f"[dtw] Task @ {wname}: {desc}", flush=True)
        if task_id == "wave_right":
            drive_pose_seq(3.2, lambda p, t: (gesture_wave_right(t, 3.2), STAND_HEIGHT_M))
        elif task_id == "sit_double_wave":
            drive_pose_seq(2.4, lambda p, t: stand_to_sit_pose(p))
            drive_pose_seq(3.4, lambda p, t: (gesture_sit_double_wave(t, 3.4), BASE_SPIKE_HEIGHT_M))
            drive_pose_seq(2.8, lambda p, t: (gesture_sit_clap(t, 2.8), BASE_SPIKE_HEIGHT_M))
            drive_pose_seq(2.4, lambda p, t: sit_to_stand_pose(p))
        elif task_id == "salute_scan":
            drive_pose_seq(2.8, lambda p, t: (gesture_salute_right(t, 2.8), STAND_HEIGHT_M))
            spin_360(3.2)
        elif task_id == "inspect_rack":
            spin_360(2.8)
        elif task_id == "dock_finish":
            # Smoothly turn to dock heading (0 deg) with stepping gait before sitting flush!
            y_start = yaw
            d_yaw = ((DOCK_YAW - y_start + math.pi) % (2.0 * math.pi)) - math.pi
            n_t = max(1, int(round(max(0.8, abs(d_yaw) / 1.2) / dt)))
            for k in range(n_t):
                yaw = y_start + d_yaw * quintic_scurve(k / float(max(1, n_t - 1)))
                cycle = (cycle + dt * 1.6) % 1.0
                q_cur = bob_free_wave(0.0, 0.0, 1.0 if d_yaw >= 0 else -1.0, cycle, swing_h=0.036)
                if not tick(1):
                    break
            yaw = DOCK_YAW
            drive_pose_seq(2.6, lambda p, t: stand_to_sit_pose(p))
            drive_pose_seq(2.4, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))

    _save_named(mapper, args.maps_dir)
    if args.topdown_png:
        try:
            import cv2 as _cv2
            H, W = mapper.H, mapper.W
            S = 6
            canvas = np.full((H * S, W * S, 3), (38, 30, 24), dtype=np.uint8)
            fm = _cv2.resize((mapper.occ_grid == 0).astype(np.uint8), (W * S, H * S), interpolation=_cv2.INTER_NEAREST)
            om = _cv2.resize((mapper.occ_grid == 100).astype(np.uint8), (W * S, H * S), interpolation=_cv2.INTER_NEAREST)
            canvas[fm > 0] = (72, 62, 50)
            canvas[om > 0] = (230, 235, 245)
            pts, cols = mapper.get_display_cloud(z_min=0.18, z_max=2.90)
            for (px, py, pz), (cr, cg, cb) in zip(pts, cols):
                r, c = mapper.w2rc(float(px), float(py))
                _cv2.circle(canvas, (c * S, r * S), 1, (int(cb * 255), int(cg * 255), int(cr * 255)), -1)
            poly = np.array([[mapper.w2rc(px, py)[1] * S, mapper.w2rc(px, py)[0] * S] for px, py in planned_pts], dtype=np.int32)
            if len(poly) >= 2:
                _cv2.polylines(canvas, [poly], False, (255, 215, 0), 3, _cv2.LINE_AA)
            for idx, (wn, wx, wy, _, _) in enumerate(MISSION_WAYPOINTS[:-1]):
                r, c = mapper.w2rc(wx, wy)
                col = (210, 70, 255) if idx == 0 else (50, 255, 130)
                _cv2.circle(canvas, (c * S, r * S), 9, col, -1, _cv2.LINE_AA)
                _cv2.putText(canvas, wn, (c * S + 12, r * S + 5), _cv2.FONT_HERSHEY_SIMPLEX, 0.50, (16, 22, 32), 4, _cv2.LINE_AA)
                _cv2.putText(canvas, wn, (c * S + 12, r * S + 5), _cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 2, _cv2.LINE_AA)
            out = np.full((canvas.shape[0] + 64, canvas.shape[1], 3), (13, 19, 28), dtype=np.uint8)
            out[64:, :] = canvas
            _cv2.putText(out, "Isaac Sim Digital Twin Warehouse: Live 2D Map + 3D MultiScan136 Cloud + A* Loop", (16, 27), _cv2.FONT_HERSHEY_SIMPLEX, 0.50, (125, 227, 255), 2, _cv2.LINE_AA)
            _cv2.putText(out, f"{len(mapper.voxels):,} height-colored 3D voxels  |  0.06 m/px  |  Real Warehouse Racks, AprilTags, Security Gate & Dock", (16, 51), _cv2.FONT_HERSHEY_SIMPLEX, 0.40, (184, 199, 220), 1, _cv2.LINE_AA)
            Path(args.topdown_png).parent.mkdir(parents=True, exist_ok=True)
            _cv2.imwrite(args.topdown_png, out)
            print(f"[dtw] Saved top-down warehouse map -> {args.topdown_png}", flush=True)
        except Exception as e:
            print(f"[dtw] Top-down error: {e}", flush=True)

    phase_str = "MISSION COMPLETE"
    task_str = f"Docked & charging! {len(mapper.voxels):,} voxels saved."
    print(f"[dtw] === MISSION COMPLETE in {time.time() - t0:.1f}s (frames={rec_frames}, voxels={len(mapper.voxels):,}) ===", flush=True)

    hold_t0 = time.time()
    while sim_app.is_running():
        tick(1)
        if ff_proc is not None and (not closed_ff) and (time.time() - hold_t0) >= 2.0:
            closed_ff = True
            try:
                ff_proc.stdin.close()
                ff_proc.wait(timeout=15)
            except Exception:
                pass
            print(f"[dtw] MP4 finalized -> {args.record_mp4} ({rec_frames} frames)", flush=True)
        if args.auto_exit_after_s > 0.0 and (time.time() - hold_t0) >= args.auto_exit_after_s:
            break

    if ff_proc is not None and not closed_ff:
        try:
            ff_proc.stdin.close()
            ff_proc.wait(timeout=15)
        except Exception:
            pass
    sim_app.close()


def _save_named(mapper: LiveFactoryMapper, out_dir: str):
    """Save specifically as small_warehouse_map.{pgm,yaml} + small_warehouse_pointcloud_3d.ply."""
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    pgm = np.full((mapper.H, mapper.W), 205, dtype=np.uint8)
    pgm[mapper.occ_grid == 0] = 254
    pgm[mapper.occ_grid == 100] = 0
    pgm_p = out / "small_warehouse_map.pgm"
    with open(pgm_p, "wb") as f:
        f.write(f"P5\n{mapper.W} {mapper.H}\n255\n".encode("ascii"))
        f.write(pgm.tobytes())
    yaml_p = out / "small_warehouse_map.yaml"
    yaml_p.write_text(
        "image: small_warehouse_map.pgm\n"
        f"resolution: {mapper.res:.3f}\n"
        f"origin: [{mapper.xmin:.3f}, {mapper.ymin:.3f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    pts, cols = mapper.get_display_cloud(z_min=0.18, z_max=2.90)
    ply_p = out / "small_warehouse_pointcloud_3d.ply"
    if len(pts) > 0:
        rgb_u8 = np.clip(cols * 255.0, 0, 255).astype(np.uint8)
        with open(ply_p, "w") as f:
            f.write("ply\nformat ascii 1.0\n")
            f.write(f"element vertex {len(pts)}\n")
            f.write("property float x\nproperty float y\nproperty float z\n")
            f.write("property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n")
            for (px, py, pz), (r, g, b) in zip(pts, rgb_u8):
                f.write(f"{px:.3f} {py:.3f} {pz:.3f} {int(r)} {int(g)} {int(b)}\n")
    return pgm_p, yaml_p, ply_p


if __name__ == "__main__":
    main()
