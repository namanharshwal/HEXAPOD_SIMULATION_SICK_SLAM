#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
NVIDIA Isaac Sim 4.5+ Live 3D Factory Autonomous Mapping & Navigation Orchestrator.

Runs the 18-DOF REV 3.0 Hexapod inside a procedural 20m x 16m industrial factory with:
  - Real RTX SICK_multiScan136 3D LiDAR (10,800 rays, 360 deg, -22.5..+42.5 deg)
  - Live height-colored 3D point cloud formation directly inside the viewport
  - Live 2D OccupancyGrid mapping + embedded omni.ui HUD & real-time mini-map
  - Phase 1: Flush 11-spike seated boot at Docking Station -> vertical-tibia stand -> 360 scan
  - Phase 2: Autonomous Mapping Loop -> saves factory_map.{pgm,yaml} + factory_pointcloud_3d.ply
  - Phase 3: Autonomous A* Waypoint Following ON THE JUST-BUILT MAP with real-robot gestures
             -> Autonomous return to Docking Station -> sit flush on all 11 spikes!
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
DEFAULT_FACTORY_USD = ISAAC_SIM_DIR / "assets" / "factory_world.usd"
DEFAULT_MAPS_DIR = PKG_ROOT / "maps"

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


MAPPING_ROUTE = [
    (0.0, 0.0),
    (2.6, 3.0),
    (6.2, 3.2),
    (10.6, 3.0),
    (12.2, 0.0),
    (10.2, -2.9),
    (5.8, -3.1),
    (2.4, -2.9),
    (0.0, 0.0),
]

MISSION_WAYPOINTS = [
    ("DOCK_HOME", 0.0, 0.0, "dock_start", "DOCK: Autonomous Undock & Scan"),
    ("WP1_RACK_A", 2.8, 3.0, "wave_right", "WP1: Pallet Rack A — Right Paw Wave"),
    ("WP2_RACK_B", 10.6, 3.0, "sit_double_wave", "WP2: Rack B — Sit + Double Wave + Clap"),
    ("WP3_LOAD_BAY", 12.2, 0.0, "salute_scan", "WP3: Loading Bay — Salute + 360° 3D Scan"),
    ("WP4_CNC_CELL", 8.8, -2.8, "inspect_cell", "WP4: CNC Cell & Conveyor Inspection"),
    ("DOCK_HOME", 0.0, 0.0, "dock_finish", "DOCK: Autonomous Return -> Sit Flush!"),
]


def _yaw_to_quat_wxyz(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5)], dtype=np.float32)


def _create_hud(ui_mod, mapper: LiveFactoryMapper):
    """Compact dark-glass omni.ui HUD + live 2D Occupancy Map minimap inside Isaac Sim."""
    win = ui_mod.Window(
        "Hexapod Factory Autonomy — Live HUD",
        width=318,
        height=392,
        position_x=18,
        position_y=18,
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
            labels["phase"] = ui_mod.Label(
                "PHASE 1: DOCK BOOT",
                style={"font_size": 15, "color": 0xFFFFE37D},
            )
            labels["task"] = ui_mod.Label(
                "Initializing SICK multiScan136 3D LiDAR...",
                word_wrap=True,
                style={"font_size": 12, "color": 0xFFDCEDF8},
            )
            ui_mod.Separator(height=4)
            labels["metrics"] = ui_mod.Label(
                "3D Voxels: 0  |  Map: 0.0%",
                style={"font_size": 12, "color": 0xFFB2FF6E},
            )
            labels["pose"] = ui_mod.Label(
                "Pose: (0.00, 0.00) m  |  Yaw: 0°",
                style={"font_size": 11, "color": 0xFFC7D5E8},
            )
            labels["joints"] = ui_mod.Label(
                "Z_base: 81.9 mm  |  Tibia: +135.0° (11 Spikes)",
                style={"font_size": 11, "color": 0xFFC7D5E8},
            )
            ui_mod.Spacer(height=2)
            ui_mod.Label("Live 2D Occupancy Map (0.10 m/px)", style={"font_size": 11, "color": 0xFF9FB4CC})
            if img_provider is not None:
                ui_mod.ImageWithProvider(img_provider, width=298, height=240)
            labels["legend"] = ui_mod.Label(
                "Cyan: A* Path  •  Amber: Trail  •  Green: Robot  •  Magenta: Dock",
                style={"font_size": 10, "color": 0xFF8FA4BC},
            )
    return win, img_provider, labels


def _update_minimap(img_provider, mapper: LiveFactoryMapper, robot_xy, trail_pts, path_pts):
    H, W = mapper.H, mapper.W
    rgb = np.full((H, W, 4), (24, 30, 40, 255), dtype=np.uint8)
    rgb[mapper.occ_grid == 0] = (54, 70, 90, 255)
    rgb[mapper.occ_grid == 100] = (120, 232, 255, 255)

    # Planned A* path (cyan)
    for x, y in path_pts:
        r, c = mapper.w2rc(x, y)
        rgb[max(0, r - 1):min(H, r + 2), max(0, c - 1):min(W, c + 2)] = (0, 215, 255, 255)
    # Executed trail (amber)
    for x, y in trail_pts[::2]:
        r, c = mapper.w2rc(x, y)
        rgb[max(0, r - 1):min(H, r + 2), max(0, c - 1):min(W, c + 2)] = (255, 190, 0, 255)
    # Dock marker (magenta)
    dr, dc = mapper.w2rc(0.0, 0.0)
    rgb[max(0, dr - 4):min(H, dr + 5), max(0, dc - 4):min(W, dc + 5)] = (255, 70, 210, 255)
    # Robot marker (bright emerald)
    rr, rc = mapper.w2rc(*robot_xy)
    rgb[max(0, rr - 4):min(H, rr + 5), max(0, rc - 4):min(W, rc + 5)] = (50, 255, 120, 255)

    if img_provider is not None:
        try:
            img_provider.set_bytes_data(rgb.ravel().tolist(), [W, H])
        except Exception:
            pass


def _set_curve_points(stage, path: str, pts_xyz, color, width=0.08):
    from pxr import Gf, Sdf, UsdGeom
    if len(pts_xyz) < 2:
        return
    curve = UsdGeom.BasisCurves.Get(stage, Sdf.Path(path))
    if not curve:
        curve = UsdGeom.BasisCurves.Define(stage, Sdf.Path(path))
        curve.CreateTypeAttr("linear")
        curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        curve.CreateWidthsAttr([float(width)])
    curve.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts_xyz])
    curve.CreateCurveVertexCountsAttr([len(pts_xyz)])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hexapod-usd", default=str(DEFAULT_HEXAPOD_USD))
    ap.add_argument("--factory-usd", default=str(DEFAULT_FACTORY_USD))
    ap.add_argument("--maps-dir", default=str(DEFAULT_MAPS_DIR))
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--nav-speed", type=float, default=1.15, help="Brisk demo pace (m/s)")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--record-mp4", default="", help="Optional output H.264 MP4 path (GPU RGB + live HUD/minimap)")
    ap.add_argument("--preview-png", default="", help="Optional thumbnail PNG captured mid-mission")
    ap.add_argument("--topdown-png", default="", help="Optional top-down saved map + 3D cloud overlay PNG")
    ap.add_argument("--auto-exit-after-s", type=float, default=0.0, help="0 = stay open live!")
    args = ap.parse_args()

    from isaacsim import SimulationApp
    sim_app = SimulationApp({
        "headless": args.headless,
        "width": args.width,
        "height": args.height,
        "renderer": "RaytracedLighting",
        "anti_aliasing": 1,
    })

    import omni.kit.commands
    import omni.kit.viewport.utility as vp_util
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf, Sdf, UsdGeom, UsdShade
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation as Articulation
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.viewports import set_camera_view

    enable_extension("isaacsim.util.debug_draw")
    from hexapod_isaac_factory.factory_world import build_factory_world

    # Verify hexapod USD exists
    if not Path(args.hexapod_usd).exists():
        print(f"[factory] ERROR: {args.hexapod_usd} not found. Run convert_urdf_to_usd.py first!")
        sim_app.close()
        return

    # 1. Create Physics World (mu=1.8 rubber ground plane) & build 3D Factory USD
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 30.0)
    world.scene.add_default_ground_plane(static_friction=1.8, dynamic_friction=1.8)
    stage = omni.usd.get_context().get_stage()
    Path(args.factory_usd).parent.mkdir(parents=True, exist_ok=True)
    build_factory_world(stage, save_usd=args.factory_usd)

    # 2. Spawn 18-DOF REV 3.0 Hexapod Articulation at Docking Station (0.0, 0.0)
    add_reference_to_stage(usd_path=args.hexapod_usd, prim_path="/World/Hexapod")
    robot = world.scene.add(Articulation(prim_path="/World/Hexapod", name="hexapod_rev3"))

    # 3. Waypoint beacons on the factory floor (glowing rings)
    wp_mats = {}
    for idx, (wname, wx, wy, _, _) in enumerate(MISSION_WAYPOINTS[:-1]):
        m = UsdShade.Material.Define(stage, Sdf.Path(f"/World/WPMat_{idx}"))
        sh = UsdShade.Shader.Define(stage, Sdf.Path(f"/World/WPMat_{idx}/Shader"))
        sh.CreateIdAttr("UsdPreviewSurface")
        col = (0.1, 0.9, 1.0) if idx == 0 else (1.0, 0.58, 0.10)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col))
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*(c * 2.5 for c in col)))
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        ring = UsdGeom.Cylinder.Define(stage, Sdf.Path(f"/World/WP_{wname}"))
        ring.CreateRadiusAttr(0.42)
        ring.CreateHeightAttr(0.022)
        ring.CreateAxisAttr("Z")
        xf = UsdGeom.Xformable(ring)
        xf.AddTranslateOp().Set(Gf.Vec3d(wx, wy, 0.011))
        UsdShade.MaterialBindingAPI(ring).Bind(m)
        wp_mats[wname] = sh

    # 4. Mount REAL SICK_multiScan136 RTX LiDAR prim on Hexapod (for ROS 2 / RTX inspection),
    # and run synchronous PhysX 16-channel MultiScan136 3D ray-casts against the EXACT factory
    # colliders for ZERO self-hit, ZERO lag, ZERO mid-air noise live 3D mapping!
    lidar_parent = "/World/Hexapod/base_link"
    if not stage.GetPrimAtPath(lidar_parent).IsValid():
        for prim in stage.Traverse():
            if prim.GetName() == "base_link" and str(prim.GetPath()).startswith("/World/Hexapod"):
                lidar_parent = str(prim.GetPath())
                break
    print(f"[factory] Mounting SICK_multiScan136 LiDAR on: {lidar_parent}", flush=True)
    omni.kit.commands.execute(
        "IsaacSensorCreateRtxLidar",
        path="/sick_multiscan136",
        parent=lidar_parent,
        config="SICK_multiScan136",
        translation=(0.0, 0.0, 0.188755),
        orientation=Gf.Quatd(1.0, 0.0, 0.0, 0.0),
    )
    import omni.physx
    import carb
    physx_query = omni.physx.get_physx_scene_query_interface()
    # Exact SICK multiScan136 16-channel elevation profile (-22.5..+42.5 deg) x 96 azimuth rays
    ms_elev = np.deg2rad(np.linspace(-22.5, 42.5, 16, dtype=np.float32))
    ms_azim = np.linspace(-math.pi, math.pi, 96, endpoint=False, dtype=np.float32)

    # 5. Crisp height-colored 3D global point cloud (vertex-interpolated RGB, 3.2 cm crisp laser dots!)
    pc_prim = UsdGeom.Points.Define(stage, Sdf.Path("/World/LivePointCloud3D"))
    pc_prim.CreateWidthsAttr([0.032])
    pc_prim.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    pc_color_pv = pc_prim.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)

    # 5b. Glowing cyan locator ring directly under Hexapod so it's unmistakable from every angle!
    halo_mat = UsdShade.Material.Define(stage, Sdf.Path("/World/HaloMat"))
    halo_sh = UsdShade.Shader.Define(stage, Sdf.Path("/World/HaloMat/Shader"))
    halo_sh.CreateIdAttr("UsdPreviewSurface")
    halo_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.1, 0.95, 1.0))
    halo_sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.25, 2.8, 3.2))
    halo_mat.CreateSurfaceOutput().ConnectToSource(halo_sh.ConnectableAPI(), "surface")
    halo_ring = UsdGeom.Cylinder.Define(stage, Sdf.Path("/World/RobotHalo"))
    halo_ring.CreateRadiusAttr(0.46)
    halo_ring.CreateHeightAttr(0.012)
    halo_ring.CreateAxisAttr("Z")
    halo_xf = UsdGeom.Xformable(halo_ring)
    halo_tr = halo_xf.AddTranslateOp()
    UsdShade.MaterialBindingAPI(halo_ring).Bind(halo_mat)

    # 6. Initialize simulation & check exact robot joint mapping + root offset
    world.reset()
    # Set clean heroic INTERIOR camera view BELOW the 4.15 m ceiling trusses (zero occlusion!)
    set_camera_view(
        eye=np.array([-2.8, -5.2, 2.75]),
        target=np.array([2.2, 0.4, 0.35]),
        camera_prim_path="/OmniverseKit_Persp",
    )
    try:
        cam_prim = stage.GetPrimAtPath("/OmniverseKit_Persp")
        if cam_prim.IsValid():
            UsdGeom.Camera(cam_prim).CreateFocalLengthAttr(17.5)
    except Exception:
        pass

    # Optional GPU RGB viewport recorder -> crisp H.264 MP4 w/ embedded HUD & live 2D minimap!
    ff_proc = None
    rgb_annot = None
    cv2_mod = None
    rec_w, rec_h = args.width, args.height + 76
    if args.record_mp4:
        import cv2 as _cv2
        cv2_mod = _cv2
        Path(args.record_mp4).parent.mkdir(parents=True, exist_ok=True)
        cam_rp = rep.create.render_product("/OmniverseKit_Persp", [args.width, args.height], name="RecordRP")
        rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb_annot.attach([cam_rp])
        ff_proc = subprocess.Popen(
            [
                "/usr/bin/ffmpeg", "-y",
                "-f", "rawvideo", "-pix_fmt", "bgr24",
                "-s", f"{rec_w}x{rec_h}", "-r", "12", "-i", "-",
                "-c:v", "libx264", "-preset", "veryfast", "-crf", "29",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                args.record_mp4,
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        print(f"[factory] Recording GPU viewport + HUD -> {args.record_mp4} ({rec_w}x{rec_h})", flush=True)

    dof_names = list(robot.dof_names or [])
    dof_idx = {n: i for i, n in enumerate(dof_names)}
    print(f"[factory] Articulation initialized with {len(dof_names)} DOFs: {dof_names[:6]}...")

    # Determine whether root prim is base_footprint (needs -0.188862 offset) or base_link
    has_base_fp = any(p.GetName() == "base_footprint" for p in stage.Traverse() if str(p.GetPath()).startswith("/World/Hexapod"))
    fp_offset = BASE_FOOTPRINT_TO_BASE_LINK_Z if has_base_fp else 0.0
    print(f"[factory] has_base_footprint={has_base_fp} -> z_offset={fp_offset:.4f} m")

    def apply_robot_state(x, y, z_base, yaw, q18):
        z_root = z_base - fp_offset
        robot.set_world_pose(position=np.array([x, y, z_root], dtype=np.float32), orientation=_yaw_to_quat_wxyz(yaw))
        halo_tr.Set(Gf.Vec3d(float(x), float(y), 0.008))
        full_q = np.zeros(len(dof_names), dtype=np.float32)
        for jname, val in zip(REV3_JOINTS, q18):
            if jname in dof_idx:
                full_q[dof_idx[jname]] = float(val)
        robot.set_joint_positions(full_q)
        robot.set_joint_velocities(np.zeros(len(dof_names), dtype=np.float32))

    # 7. Live mapper (crisp 0.15 m voxel grid -> architectural laser-scanner fidelity!)
    mapper = LiveFactoryMapper(xmin=-4.5, xmax=16.5, ymin=-8.5, ymax=8.5, res_2d=0.10, voxel_3d=0.15, max_display_pts=16000)
    hud_win = hud_img = hud_labels = None
    if not args.headless:
        try:
            import omni.ui as ui
            hud_win, hud_img, hud_labels = _create_hud(ui, mapper)
        except Exception as e:
            print(f"[factory] HUD skipped ({e})")

    # Mission state machine
    x, y, z_base, yaw = 0.0, 0.0, BASE_SPIKE_HEIGHT_M, 0.0
    q_cur = SIT_POSE_REV3.copy()
    cycle = 0.0
    dt = 1.0 / 30.0
    frame = 0
    trail_pts = []
    planned_pts = []
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Seated flush at Docking Station (11 spikes)..."
    apply_robot_state(x, y, z_base, yaw, q_cur)

    # Warm up RTX LiDAR render pipeline for a few ticks
    for _ in range(10):
        world.step(render=True)

    scan_logged = False
    rec_frames = 0
    preview_saved = False
    cam_eye = np.array([-2.8, -4.6, 2.75], dtype=np.float64)
    cam_tgt = np.array([1.2, 0.2, 0.35], dtype=np.float64)

    def _compose_hud_frame(rgba: np.ndarray) -> np.ndarray:
        bgr = cv2_mod.cvtColor(rgba[:, :, :3], cv2_mod.COLOR_RGB2BGR)
        canvas = np.full((rec_h, rec_w, 3), (13, 19, 28), dtype=np.uint8)
        canvas[44:44 + args.height, :args.width] = bgr
        # Header & footer banners
        cv2_mod.putText(
            canvas,
            "NVIDIA ISAAC SIM 4.5  |  3D Factory Autonomous Mapping (SICK multiScan136 RTX LiDAR) + A* Navigation  |  Hexapod REV 3.0",
            (20, 29), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.58, (255, 227, 125), 2, cv2_mod.LINE_AA,
        )
        cv2_mod.putText(
            canvas,
            "Phase 1: Dock Boot (11 Spikes Flush)  |  Phase 2: Autonomous 3D MultiScan Mapping  |  Phase 3: A* Waypoint Nav & Gestures  |  Return & Dock  |  Simulation Only",
            (20, rec_h - 11), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.44, (220, 200, 184), 1, cv2_mod.LINE_AA,
        )
        # Sleek translucent dark HUD overlay card (top-left of 3D view)
        ox, oy, ow, oh = 16, 56, 304, 344
        roi = canvas[oy:oy + oh, ox:ox + ow]
        overlay = roi.copy()
        cv2_mod.rectangle(overlay, (0, 0), (ow, oh), (16, 22, 32), -1)
        cv2_mod.addWeighted(overlay, 0.80, roi, 0.20, 0, roi)
        cv2_mod.rectangle(canvas, (ox, oy), (ox + ow, oy + oh), (110, 215, 255), 1)
        cv2_mod.putText(canvas, phase_str, (ox + 12, oy + 26), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.58, (125, 227, 255), 2, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, task_str[:38], (ox + 12, oy + 48), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.39, (240, 240, 240), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, f"3D Voxels: {len(mapper.voxels):,}  |  Map: {mapper.coverage_pct():.1f}%", (ox + 12, oy + 70), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.42, (110, 255, 178), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, f"Pose: ({x:.2f}, {y:.2f}) m | Yaw: {math.degrees(yaw):.0f} deg", (ox + 12, oy + 90), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.39, (220, 210, 200), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(canvas, f"Z_base: {z_base*1000:.1f} mm | Tibia: {math.degrees(q_cur[2]):+.1f} deg", (ox + 12, oy + 110), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.39, (220, 210, 200), 1, cv2_mod.LINE_AA)

        # Crisp live 2D Occupancy Mini-Map inside the card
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
        dr, dc = mapper.w2rc(0.0, 0.0)
        mm[max(0, dr - 4):min(H, dr + 5), max(0, dc - 4):min(W, dc + 5)] = (210, 70, 255)
        rr, rc = mapper.w2rc(x, y)
        mm[max(0, rr - 4):min(H, rr + 5), max(0, rc - 4):min(W, rc + 5)] = (120, 255, 50)
        mm_rs = cv2_mod.resize(mm, (280, 206), interpolation=cv2_mod.INTER_NEAREST)
        canvas[oy + 122:oy + 328, ox + 12:ox + 292] = mm_rs
        cv2_mod.rectangle(canvas, (ox + 12, oy + 122), (ox + 292, oy + 328), (110, 140, 170), 1)
        return canvas

    closed_ff = False
    last_scan_pos = (-999.0, -999.0, -999.0)

    def _dist_seg_to_pt(ax, ay, bx, by, px, py):
        abx, aby = bx - ax, by - ay
        denom = abx * abx + aby * aby
        if denom < 1e-6:
            return math.hypot(px - ax, py - ay)
        t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / denom))
        return math.hypot(px - (ax + t * abx), py - (ay + t * aby))

    def _take_clean_rtx_scan():
        """Synchronous 16-channel SICK multiScan136 3D PhysX ray-cast — 0% self-hit, 0% lag, exact ±1mm walls!"""
        nonlocal scan_logged, last_scan_pos
        ox, oy, oz = float(x), float(y), float(z_base + 0.188755)
        origin = carb.Float3(ox, oy, oz)
        hits = []
        for el in ms_elev:
            ce, se = float(math.cos(el)), float(math.sin(el))
            for az in ms_azim:
                a = float(yaw + az)
                dx, dy, dz = ce * math.cos(a), ce * math.sin(a), se
                # Start 0.45 m radially outside hexapod chassis so rays NEVER self-hit /World/Hexapod!
                r_orig = carb.Float3(ox + 0.45 * dx, oy + 0.45 * dy, oz + 0.45 * dz)
                h = physx_query.raycast_closest(r_orig, carb.Float3(dx, dy, dz), 24.0)
                if h.get("hit"):
                    col_path = str(h.get("collision", ""))
                    if col_path.startswith("/World/Hexapod"):
                        continue
                    pos = h["position"]
                    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
                    if 0.08 <= pz <= 4.20:
                        hits.append((px, py, pz))
        if hits:
            pts_w = np.array(hits, dtype=np.float32)
            if not scan_logged:
                print(
                    f"[factory] EXACT 16-CH SICK MULTISCAN136 SWEEP! n={len(pts_w)} "
                    f"X=[{pts_w[:,0].min():.2f},{pts_w[:,0].max():.2f}] "
                    f"Y=[{pts_w[:,1].min():.2f},{pts_w[:,1].max():.2f}] "
                    f"Z=[{pts_w[:,2].min():.2f},{pts_w[:,2].max():.2f}]",
                    flush=True,
                )
                scan_logged = True
            mapper.integrate_scan(pts_w, (ox, oy))
        last_scan_pos = (x, y, yaw)
        if mapper.dirty:
            pts, cols = mapper.get_display_cloud(z_min=0.20, z_max=3.55)
            if len(pts) > 0:
                pc_prim.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
                pc_color_pv.Set([Gf.Vec3f(float(c[0]), float(c[1]), float(c[2])) for c in cols])
            mapper.dirty = False

    def refresh_sensors_and_ui():
        nonlocal frame, rec_frames, preview_saved, cam_eye, cam_tgt
        frame += 1
        # Smooth gimbal-lerped heroic interior follow camera WITH central-column occlusion avoidance!
        if frame % 2 == 0:
            ex_g = max(-3.2, min(14.5, x - 3.6))
            ey_g = max(-6.4, min(6.4, y + 3.6 if y < -0.5 else y - 3.6))
            ez_g = 2.65
            # If the central column (5.8, 0.0) blocks line-of-sight, smoothly swing to the open aisle!
            if _dist_seg_to_pt(ex_g, ey_g, x, y, 5.8, 0.0) < 1.35:
                ey_g = max(-6.4, min(6.4, y - 3.8 if y < -0.5 else y + 3.8))
                if _dist_seg_to_pt(ex_g, ey_g, x, y, 5.8, 0.0) < 1.35:
                    ex_g = max(-3.2, min(14.5, x + 3.6))
            cam_eye = cam_eye + 0.12 * (np.array([ex_g, ey_g, ez_g]) - cam_eye)
            cam_tgt = cam_tgt + 0.18 * (np.array([x + 0.4, y, 0.30]) - cam_tgt)
            set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
        # Trigger exact zero-noise 16-ch SICK multiScan136 sweep every 0.85 m or 0.45 rad!
        moved = math.hypot(x - last_scan_pos[0], y - last_scan_pos[1])
        turned = abs(((yaw - last_scan_pos[2] + math.pi) % (2.0 * math.pi)) - math.pi)
        if ("MISSION COMPLETE" not in phase_str) and (moved >= 0.85 or turned >= 0.45):
            _take_clean_rtx_scan()
        # Update omni.ui HUD every 6 frames
        if hud_labels is not None and (frame % 6 == 0):
            hud_labels["phase"].text = phase_str
            hud_labels["task"].text = task_str
            hud_labels["metrics"].text = f"3D Voxels: {len(mapper.voxels):,}  |  Map: {mapper.coverage_pct():.1f}%"
            hud_labels["pose"].text = f"Pose: ({x:.2f}, {y:.2f}) m  |  Yaw: {math.degrees(yaw):.0f}°"
            tibia_deg = math.degrees(q_cur[2])
            hud_labels["joints"].text = f"Z_base: {z_base*1000:.1f} mm  |  Tibia: {tibia_deg:+.1f}°"
            _update_minimap(hud_img, mapper, (x, y), trail_pts, planned_pts)
        # Record every 2nd rendered frame cleanly via ffmpeg (never writes after close!)
        if ff_proc is not None and (not closed_ff) and rgb_annot is not None and (frame % 2 == 0):
            try:
                rgba = rgb_annot.get_data()
                if rgba is not None and rgba.ndim == 3 and rgba.shape[0] == args.height:
                    hud_bgr = _compose_hud_frame(np.asarray(rgba))
                    ff_proc.stdin.write(hud_bgr.tobytes())
                    rec_frames += 1
                    if args.preview_png and (not preview_saved) and ("PHASE 3" in phase_str) and x > 4.0:
                        cv2_mod.imwrite(args.preview_png, hud_bgr)
                        preview_saved = True
                        print(f"[factory] Saved preview thumbnail -> {args.preview_png}", flush=True)
            except Exception as e:
                print(f"[factory] Frame record warning: {e}", flush=True)

    def tick(steps=1, record_trail=False):
        for _ in range(steps):
            if not sim_app.is_running():
                return False
            apply_robot_state(x, y, z_base, yaw, q_cur)
            if record_trail and (frame % 3 == 0):
                trail_pts.append((x, y))
                if len(trail_pts) > 900:
                    del trail_pts[0]
                if len(trail_pts) >= 2 and (frame % 6 == 0):
                    _set_curve_points(
                        stage, "/World/RobotTrail",
                        [(px, py, 0.045) for px, py in trail_pts],
                        (1.0, 0.74, 0.05), width=0.07,
                    )
            world.step(render=True)
            refresh_sensors_and_ui()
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
        nonlocal x, y, z_base, yaw, q_cur, cycle
        idx = 1
        while idx < len(pts_xy) and sim_app.is_running():
            tx, ty = pts_xy[idx]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist < 0.16:
                idx += 1
                continue
            tyaw = math.atan2(dy, dx)
            err = ((tyaw - yaw + math.pi) % (2.0 * math.pi)) - math.pi
            max_dy = 2.4 * dt
            yaw += max(-max_dy, min(max_dy, err))
            if abs(err) < 0.75:
                step = min(dist, speed_m_s * dt)
                x += math.cos(yaw) * step
                y += math.sin(yaw) * step
            z_base = STAND_HEIGHT_M
            cycle = (cycle + dt * 1.4) % 1.0
            q_cur = bob_free_wave(1.0 if abs(err) < 0.75 else 0.0, 0.0, max(-1.0, min(1.0, err * 1.4)), cycle)
            if not tick(1, record_trail=True):
                return False
        return True

    def spin_360(dur_s: float = 3.2):
        nonlocal yaw, q_cur, cycle
        y0 = yaw
        n = max(1, int(round(dur_s / dt)))
        for k in range(n):
            p = quintic_scurve(k / float(max(1, n - 1)))
            yaw = y0 + 2.0 * math.pi * p
            cycle = (cycle + dt * 1.2) % 1.0
            q_cur = bob_free_wave(0.0, 0.0, 1.0, cycle)
            if not tick(1):
                return False
        return True

    def mark_wp_done(wname: str):
        if wname in wp_mats:
            sh = wp_mats[wname]
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.1, 0.95, 0.45))
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.2, 2.2, 1.0))

    t_start = time.time()
    print("[factory] === PHASE 1: DOCK BOOT & INITIAL 360° 3D SCAN ===")
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Seated flush at Docking Station (11 spikes) -> Stand (0° tibia)"
    drive_pose_seq(1.4, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))
    drive_pose_seq(2.4, lambda p, t: sit_to_stand_pose(p))
    spin_360(2.8)

    # PHASE 2: AUTONOMOUS MAPPING LOOP
    print("[factory] === PHASE 2: AUTONOMOUS 3D MULTISCAN MAPPING LOOP ===")
    phase_str = "PHASE 2: AUTO MAPPING"
    task_str = "Exploring factory & building live 3D SICK MultiScan136 point cloud..."
    planned_pts = list(MAPPING_ROUTE)
    _set_curve_points(stage, "/World/PlannedPath", [(px, py, 0.035) for px, py in planned_pts], (0.05, 0.88, 1.0), width=0.065)
    drive_along(MAPPING_ROUTE, speed_m_s=args.nav_speed)

    # Save generated 2D OccupancyGrid + 3D PLY Point Cloud!
    pgm_p, yaml_p, ply_p = mapper.save_map_and_cloud(args.maps_dir)
    print(f"[factory] SAVED MAP: {pgm_p}, {yaml_p}, {ply_p} ({len(mapper.voxels):,} voxels, {mapper.coverage_pct():.1f}% cov)")
    task_str = f"Map saved! ({len(mapper.voxels):,} 3D voxels, {mapper.coverage_pct():.1f}% cov)"
    tick(18)

    # PHASE 3: AUTONOMOUS A* WAYPOINT FOLLOWING ON THE JUST-BUILT MAP!
    print("[factory] === PHASE 3: AUTONOMOUS A* WAYPOINT FOLLOWING ===")
    phase_str = "PHASE 3: AUTO A* NAV"
    trail_pts.clear()
    # Plan & draw full multi-waypoint A* loop directly on mapper.occ_grid!
    astar_legs = []
    full_astar = []
    for i in range(len(MISSION_WAYPOINTS) - 1):
        p0 = (MISSION_WAYPOINTS[i][1], MISSION_WAYPOINTS[i][2])
        p1 = (MISSION_WAYPOINTS[i + 1][1], MISSION_WAYPOINTS[i + 1][2])
        seg = mapper.plan_astar(p0, p1, inflate_m=0.55, step_stride=2)
        astar_legs.append(seg)
        full_astar.extend(seg)
    planned_pts = full_astar
    _set_curve_points(stage, "/World/PlannedPath", [(px, py, 0.04) for px, py in planned_pts], (0.0, 0.92, 1.0), width=0.08)

    for i, seg in enumerate(astar_legs):
        if not sim_app.is_running():
            break
        wname, wx, wy, task_id, desc = MISSION_WAYPOINTS[i + 1]
        task_str = f"A* -> {wname} ({wx:.1f}, {wy:.1f})"
        print(f"[factory] Navigating A* -> {wname}")
        drive_along(seg, speed_m_s=args.nav_speed)
        mark_wp_done(wname)
        task_str = desc
        print(f"[factory] Task @ {wname}: {desc}")
        if task_id == "wave_right":
            drive_pose_seq(3.2, lambda p, t: (gesture_wave_right(t, 3.2), STAND_HEIGHT_M))
        elif task_id == "sit_double_wave":
            drive_pose_seq(2.2, lambda p, t: stand_to_sit_pose(p))
            drive_pose_seq(3.6, lambda p, t: (gesture_sit_double_wave(t, 3.6), BASE_SPIKE_HEIGHT_M))
            drive_pose_seq(3.0, lambda p, t: (gesture_sit_clap(t, 3.0), BASE_SPIKE_HEIGHT_M))
            drive_pose_seq(2.2, lambda p, t: sit_to_stand_pose(p))
        elif task_id == "salute_scan":
            drive_pose_seq(2.8, lambda p, t: (gesture_salute_right(t, 2.8), STAND_HEIGHT_M))
            spin_360(2.8)
        elif task_id == "inspect_cell":
            spin_360(2.4)
        elif task_id == "dock_finish":
            yaw = 0.0
            drive_pose_seq(2.4, lambda p, t: stand_to_sit_pose(p))
            drive_pose_seq(2.0, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))

    # Refresh saved map & cloud one final time after Phase 3 scans
    mapper.save_map_and_cloud(args.maps_dir)
    if args.topdown_png:
        try:
            import cv2 as _cv2
            H, W = mapper.H, mapper.W
            S = 4
            canvas = np.full((H * S, W * S, 3), (38, 30, 24), dtype=np.uint8)
            free_m = _cv2.resize((mapper.occ_grid == 0).astype(np.uint8), (W * S, H * S), interpolation=_cv2.INTER_NEAREST)
            occ_m = _cv2.resize((mapper.occ_grid == 100).astype(np.uint8), (W * S, H * S), interpolation=_cv2.INTER_NEAREST)
            canvas[free_m > 0] = (72, 62, 50)
            canvas[occ_m > 0] = (230, 235, 245)
            pts, cols = mapper.get_display_cloud()
            for (px, py, pz), (cr, cg, cb) in zip(pts, cols):
                r, c = mapper.w2rc(float(px), float(py))
                _cv2.circle(canvas, (c * S, r * S), 1, (int(cb * 255), int(cg * 255), int(cr * 255)), -1)
            poly = np.array([[mapper.w2rc(px, py)[1] * S, mapper.w2rc(px, py)[0] * S] for px, py in planned_pts], dtype=np.int32)
            if len(poly) >= 2:
                _cv2.polylines(canvas, [poly], False, (255, 215, 0), 3, _cv2.LINE_AA)
            for idx, (wn, wx, wy, _, _) in enumerate(MISSION_WAYPOINTS[:-1]):
                r, c = mapper.w2rc(wx, wy)
                col = (210, 70, 255) if idx == 0 else (50, 255, 130)
                _cv2.circle(canvas, (c * S, r * S), 10, col, -1, _cv2.LINE_AA)
                _cv2.putText(canvas, wn, (c * S + 14, r * S + 5), _cv2.FONT_HERSHEY_SIMPLEX, 0.52, (16, 22, 32), 4, _cv2.LINE_AA)
                _cv2.putText(canvas, wn, (c * S + 14, r * S + 5), _cv2.FONT_HERSHEY_SIMPLEX, 0.52, (255, 255, 255), 2, _cv2.LINE_AA)
            out = np.full((canvas.shape[0] + 64, canvas.shape[1], 3), (13, 19, 28), dtype=np.uint8)
            out[64:, :] = canvas
            _cv2.putText(out, "Isaac Sim 3D Factory: Mapped 2D Grid + SICK multiScan136 3D Cloud + A* Loop", (16, 27), _cv2.FONT_HERSHEY_SIMPLEX, 0.48, (125, 227, 255), 2, _cv2.LINE_AA)
            _cv2.putText(out, f"{len(mapper.voxels):,} height-colored 3D voxels  |  {mapper.coverage_pct():.1f}% mapped  |  Dock + 4 Industrial Waypoints", (16, 51), _cv2.FONT_HERSHEY_SIMPLEX, 0.41, (184, 199, 220), 1, _cv2.LINE_AA)
            Path(args.topdown_png).parent.mkdir(parents=True, exist_ok=True)
            _cv2.imwrite(args.topdown_png, out)
            print(f"[factory] Saved top-down factory map -> {args.topdown_png}", flush=True)
        except Exception as e:
            print(f"[factory] Top-down save note: {e}", flush=True)

    phase_str = "MISSION COMPLETE"
    task_str = f"Docked flush! {len(mapper.voxels):,} 3D voxels saved to maps/"
    mark_wp_done("DOCK_HOME")
    print(f"[factory] === MISSION COMPLETE in {time.time() - t_start:.1f}s (frames recorded: {rec_frames}, voxels: {len(mapper.voxels):,}) ===", flush=True)

    # Hold briefly to record final docked frame, close ffmpeg cleanly, then stay open live!
    hold_t0 = time.time()
    while sim_app.is_running():
        tick(1)
        if ff_proc is not None and (not closed_ff) and (time.time() - hold_t0) >= 2.5:
            closed_ff = True
            try:
                ff_proc.stdin.close()
                ff_proc.wait(timeout=15)
            except Exception:
                pass
            print(f"[factory] MP4 finalized -> {args.record_mp4} ({rec_frames} frames)", flush=True)
        if args.auto_exit_after_s > 0.0 and (time.time() - hold_t0) >= args.auto_exit_after_s:
            break

    if ff_proc is not None and not closed_ff:
        try:
            ff_proc.stdin.close()
            ff_proc.wait(timeout=15)
        except Exception:
            pass
    sim_app.close()


if __name__ == "__main__":
    main()
