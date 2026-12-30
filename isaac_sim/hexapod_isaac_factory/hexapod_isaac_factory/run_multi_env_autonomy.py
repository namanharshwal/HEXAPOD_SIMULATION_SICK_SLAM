#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Unified Multi-Environment Autonomous Mapping, 3D Point Cloud Formation & A* Waypoint
Navigation Suite for NVIDIA Isaac Sim 4.5 (18-DOF Hexapod REV 3.0).

Supports official photorealistic NVIDIA Isaac Sim 4.5 environments:
  - hospital             (Hospital/hospital.usd)
  - office               (Office/office.usd)
  - warehouse_forklifts  (Simple_Warehouse/warehouse_with_forklifts.usd)

Renders a crisp 1280x720 3-panel broadcast video per environment:
  LEFT       (680x652): Unobstructed Isaac Sim RTX viewport (auto ray-checked chase cam!)
  TOP-RIGHT  (600x326): Live orbiting 3D Point Cloud Formation + glowing laser rays
  BOTTOM-RIGHT(600x326): Live 2D Occupancy Grid + cyan A* path + amber trail + HUD
Also saves ROS-compatible maps/<env>_map.{pgm,yaml} + <env>_pointcloud_3d.ply + overlay PNG.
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

if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from hexapod_isaac_factory.hexapod_controller import (
    BASE_FOOTPRINT_TO_BASE_LINK_Z,
    BASE_SPIKE_HEIGHT_M,
    REV3_JOINTS,
    SIT_POSE_REV3,
    STAND_HEIGHT_M,
    bob_free_wave,
    gesture_salute_right,
    gesture_sit_clap,
    gesture_sit_double_wave,
    gesture_wave_right,
    quintic_scurve,
    sit_to_stand_pose,
    stand_to_sit_pose,
)
from hexapod_isaac_factory.mapping_and_planner import LiveFactoryMapper, height_to_rgb
from hexapod_isaac_factory.run_dtw_warehouse_autonomy import (
    _build_realistic_dock,
    _yaw_to_quat_wxyz,
)

# Verified obstacle-free presets from probe_isaac_envs.py top-down maps (all floor_z = 0.0000 m!)
ENV_PRESETS = {
    "hospital": {
        "title": "Hospital Atrium & Ward (hospital.usd)",
        "url": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/Isaac/Environments/Hospital/hospital.usd",
        "bounds": (-12.0, 12.0, -3.5, 16.0),
        "res_2d": 0.12,
        "voxel_3d": 0.18,
        "z_floor": 0.0,
        "dock_xy": (1.5, -0.8),
        "dock_yaw": 0.0,
        "mapping_route": [
            (1.5, -0.8), (6.6, -0.5), (6.5, 5.5), (6.0, 10.6),
            (-3.0, 10.6), (-3.0, 13.0), (5.5, 13.0), (6.5, 5.5),
            (6.6, -0.5), (1.5, -0.8),
        ],
        "waypoints": [
            ("DOCK_HOME", 1.5, -0.8, "dock_start", "DOCK: Undock & 360 Scan"),
            ("WP1_ATRIUM", 6.5, 5.0, "wave_right", "WP1: Hospital Atrium - Wave"),
            ("WP2_NORTH_WARD", -2.5, 10.8, "sit_double_wave", "WP2: Ward Hall - Sit+Wave"),
            ("WP3_EAST_WING", 5.5, 12.8, "salute_scan", "WP3: East Wing - Salute"),
            ("DOCK_HOME", 1.5, -0.8, "dock_finish", "DOCK: Return & Sit Flush"),
        ],
        "fill_lights": [
            (1.5, 0.0, 3.2, 2600.0),
            (6.5, 4.5, 3.2, 3400.0),
            (6.0, 10.6, 3.2, 3800.0),
            (1.0, 10.8, 3.2, 4200.0),
            (-3.0, 11.8, 3.2, 4200.0),
            (4.5, 13.0, 3.2, 4200.0),
        ],
        "inflate_m": 0.42,
        "ray_range": 16.0,
        "cloud_z_max": 3.0,
        "cam_dist": 2.25,
        "cam_z": 1.20,
    },
    "office": {
        "title": "Corporate Office (office.usd)",
        "url": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/Isaac/Environments/Office/office.usd",
        "bounds": (-14.0, 6.5, -10.5, 13.0),
        "res_2d": 0.12,
        "voxel_3d": 0.18,
        "z_floor": 0.0,
        "dock_xy": (1.8, -4.0),
        "dock_yaw": 1.57,
        "mapping_route": [
            (1.8, -4.0), (2.0, 3.0), (-0.5, 7.0), (-7.0, 7.2),
            (-11.0, 4.0), (-11.0, -3.5), (-6.5, -6.2), (1.8, -4.0),
        ],
        "waypoints": [
            ("DOCK_HOME", 1.8, -4.0, "dock_start", "DOCK: Undock & 360 Scan"),
            ("WP1_EAST_HALL", 1.8, 4.5, "wave_right", "WP1: East Hall - Wave"),
            ("WP2_NORTH_POD", -6.5, 7.2, "sit_double_wave", "WP2: North Pod - Sit+Wave"),
            ("WP3_WEST_WING", -10.8, -0.5, "salute_scan", "WP3: West Wing - Salute"),
            ("DOCK_HOME", 1.8, -4.0, "dock_finish", "DOCK: Return & Sit Flush"),
        ],
        "fill_lights": [
            (1.8, -2.5, 3.0, 2400.0),
            (1.8, 3.8, 3.0, 2800.0),
            (-2.5, 7.2, 3.0, 3600.0),
            (-7.8, 7.2, 3.0, 3600.0),
            (-11.0, 1.5, 3.0, 3800.0),
            (-10.8, -4.0, 3.0, 3400.0),
            (-5.0, -6.2, 3.0, 3000.0),
        ],
        "inflate_m": 0.38,
        "ray_range": 14.0,
        "cloud_z_max": 2.8,
        "cam_dist": 2.15,
        "cam_z": 1.15,
    },
    "warehouse_forklifts": {
        "title": "Forklift Warehouse (warehouse_with_forklifts.usd)",
        "url": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/4.5/Isaac/Environments/Simple_Warehouse/warehouse_with_forklifts.usd",
        "bounds": (-11.5, 9.5, -8.5, 18.0),
        "res_2d": 0.12,
        "voxel_3d": 0.18,
        "z_floor": 0.0,
        "dock_xy": (-4.5, -5.5),
        "dock_yaw": 0.0,
        "mapping_route": [
            (-4.5, -5.5), (0.0, -5.5), (5.8, -4.5), (6.5, 4.0),
            (5.0, 12.0), (-3.0, 11.5), (-5.5, 5.0), (-6.0, -1.5), (-4.5, -5.5),
        ],
        "waypoints": [
            ("DOCK_HOME", -4.5, -5.5, "dock_start", "DOCK: Undock & 360 Scan"),
            ("WP1_FORKLIFT", 5.8, -4.2, "wave_right", "WP1: Forklift Bay - Wave"),
            ("WP2_NORTH_BAY", 4.5, 12.0, "sit_double_wave", "WP2: North Bay - Sit+Wave"),
            ("WP3_RACK_WALL", -5.5, 6.0, "salute_scan", "WP3: Pallet Racks - Salute"),
            ("DOCK_HOME", -4.5, -5.5, "dock_finish", "DOCK: Return & Sit Flush"),
        ],
        "fill_lights": [],
        "inflate_m": 0.48,
        "ray_range": 18.0,
        "cloud_z_max": 3.5,
        "cam_dist": 2.65,
        "cam_z": 1.38,
    },
}

# Crisp 1280 x 720 3-panel broadcast layout (compact fast MP4, crystal clear on GitHub!)
CANVAS_W, CANVAS_H = 1280, 720
TOP_H, BOT_H = 38, 30
LEFT_W, LEFT_H = 680, 652     # 38 + 652 + 30 = 720
RIGHT_W, RIGHT_H = 600, 326   # 680 + 600 = 1280, 326 * 2 = 652


def _make_colorbar(w: int = 136, h: int = 9) -> np.ndarray:
    zs = np.linspace(0.18, 2.90, w, dtype=np.float32)
    rgb = height_to_rgb(zs, zmin=0.18, zmax=2.90)
    bar = np.zeros((h, w, 3), dtype=np.uint8)
    bar[:, :, 0] = np.clip(rgb[:, 2] * 255.0, 0, 255).astype(np.uint8)[None, :]
    bar[:, :, 1] = np.clip(rgb[:, 1] * 255.0, 0, 255).astype(np.uint8)[None, :]
    bar[:, :, 2] = np.clip(rgb[:, 0] * 255.0, 0, 255).astype(np.uint8)[None, :]
    return bar


def _project_3d(pts: np.ndarray, center: np.ndarray, az: float, el: float, dist: float, f: float):
    ca, sa = math.cos(az), math.sin(az)
    ce, se = math.cos(el), math.sin(el)
    cdir = np.array([ce * ca, ce * sa, se], dtype=np.float32)
    right = np.array([-sa, ca, 0.0], dtype=np.float32)
    up = np.array([-se * ca, -se * sa, ce], dtype=np.float32)
    rel = pts.astype(np.float32) - center[None, :]
    z_cam = dist - (rel @ cdir)
    valid = z_cam > 0.6
    sx = RIGHT_W * 0.5 + f * (rel @ right) / np.maximum(z_cam, 0.6)
    sy = RIGHT_H * 0.5 + 8.0 - f * (rel @ up) / np.maximum(z_cam, 0.6)
    return sx, sy, z_cam, valid


def _save_env_outputs(mapper: LiveFactoryMapper, out_dir: str, prefix: str, z_min: float, z_max: float):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    pgm = np.full((mapper.H, mapper.W), 205, dtype=np.uint8)
    pgm[mapper.occ_grid == 0] = 254
    pgm[mapper.occ_grid == 100] = 0
    pgm_p = out / f"{prefix}_map.pgm"
    with open(pgm_p, "wb") as f:
        f.write(f"P5\n{mapper.W} {mapper.H}\n255\n".encode("ascii"))
        f.write(pgm.tobytes())
    yaml_p = out / f"{prefix}_map.yaml"
    yaml_p.write_text(
        f"image: {prefix}_map.pgm\n"
        f"resolution: {mapper.res:.3f}\n"
        f"origin: [{mapper.xmin:.3f}, {mapper.ymin:.3f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    pts, cols = mapper.get_display_cloud(z_min=z_min, z_max=z_max)
    ply_p = out / f"{prefix}_pointcloud_3d.ply"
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--env", required=True, choices=list(ENV_PRESETS.keys()))
    ap.add_argument("--hexapod-usd", default=str(DEFAULT_HEXAPOD_USD))
    ap.add_argument("--maps-dir", default=str(DEFAULT_MAPS_DIR))
    ap.add_argument("--record-mp4", default="")
    ap.add_argument("--preview-png", default="")
    ap.add_argument("--overlay-png", default="")
    ap.add_argument("--nav-speed", type=float, default=0.62)
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()

    cfg = ENV_PRESETS[args.env]
    xmin, xmax, ymin, ymax = cfg["bounds"]
    dock_xy = tuple(cfg["dock_xy"])
    dock_yaw = float(cfg["dock_yaw"])
    z_floor = float(cfg["z_floor"])
    mapping_route = [tuple(p) for p in cfg["mapping_route"]]
    waypoints = cfg["waypoints"]
    ray_range = float(cfg["ray_range"])
    cloud_z_max = float(cfg["cloud_z_max"])
    span_x, span_y = xmax - xmin, ymax - ymin
    span_max = max(span_x, span_y)

    from isaacsim import SimulationApp
    sim_app = SimulationApp({
        "headless": args.headless,
        "width": LEFT_W,
        "height": LEFT_H,
        "renderer": "RaytracedLighting",
        "anti_aliasing": 1,
    })

    import carb
    import cv2
    import omni.kit.commands
    import omni.physx
    import omni.replicator.core as rep
    import omni.usd
    from pxr import Gf, Sdf, UsdGeom, UsdLux
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation as Articulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.viewports import set_camera_view

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 30.0)
    stage = omni.usd.get_context().get_stage()
    print(f"[multienv] Loading {args.env}: {cfg['url']}", flush=True)
    add_reference_to_stage(usd_path=cfg["url"], prim_path="/World/Env")
    for _ in range(20):
        sim_app.update()

    # Optional subtle bay fill lights (environments already ship with their own PBR lighting!)
    for i, (lx, ly, lz, inten) in enumerate(cfg["fill_lights"]):
        rl = UsdLux.RectLight.Define(stage, Sdf.Path(f"/World/Fill_{i}"))
        rl.CreateWidthAttr(2.4); rl.CreateHeightAttr(1.6); rl.CreateIntensityAttr(float(inten))
        rl.CreateColorAttr(Gf.Vec3f(0.98, 0.99, 1.0))
        UsdGeom.Xformable(rl).AddTranslateOp().Set(Gf.Vec3d(lx, ly, lz))

    # Soft ceiling-mounted robot inspection light follows the Hexapod so dark corridors stay bright & crisp!
    follow_light = UsdLux.SphereLight.Define(stage, Sdf.Path("/World/RobotFollowLight"))
    follow_light.CreateRadiusAttr(0.32)
    follow_light.CreateIntensityAttr(2600.0)
    follow_light.CreateColorAttr(Gf.Vec3f(0.96, 0.98, 1.0))
    follow_light_op = UsdGeom.Xformable(follow_light).AddTranslateOp()

    _build_realistic_dock(stage, dock_xy, yaw=dock_yaw)
    add_reference_to_stage(usd_path=args.hexapod_usd, prim_path="/World/Hexapod")
    robot = world.scene.add(Articulation(prim_path="/World/Hexapod", name="hexapod_rev3"))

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

    pc_prim = UsdGeom.Points.Define(stage, Sdf.Path("/World/LivePointCloud3D"))
    pc_prim.CreateWidthsAttr([0.028])
    pc_prim.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    pc_color_pv = pc_prim.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)

    physx_query = omni.physx.get_physx_scene_query_interface()
    ms_elev = np.deg2rad(np.linspace(-20.0, 38.0, 14, dtype=np.float32))
    ms_azim = np.linspace(-math.pi, math.pi, 90, endpoint=False, dtype=np.float32)

    world.get_physics_context().set_gravity(0.0)
    world.reset()
    for _ in range(8):
        world.step(render=True)

    cam_rp = rep.create.render_product("/OmniverseKit_Persp", [LEFT_W, LEFT_H], name="MultiEnvRP")
    rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annot.attach([cam_rp])

    cam_prim = stage.GetPrimAtPath("/OmniverseKit_Persp")
    if cam_prim.IsValid():
        UsdGeom.Camera(cam_prim).CreateFocalLengthAttr(16.5)

    ff_proc = None
    if args.record_mp4:
        Path(args.record_mp4).parent.mkdir(parents=True, exist_ok=True)
        ff_proc = subprocess.Popen(
            [
                "/usr/bin/ffmpeg", "-y",
                "-f", "rawvideo", "-pix_fmt", "bgr24",
                "-s", f"{CANVAS_W}x{CANVAS_H}", "-r", "15", "-i", "-",
                "-c:v", "libx264", "-preset", "medium", "-crf", "27",
                "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                args.record_mp4,
            ],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

    dof_names = list(robot.dof_names or [])
    dof_idx = {n: i for i, n in enumerate(dof_names)}
    has_base_fp = any(p.GetName() == "base_footprint" for p in stage.Traverse() if str(p.GetPath()).startswith("/World/Hexapod"))
    fp_offset = BASE_FOOTPRINT_TO_BASE_LINK_Z if has_base_fp else 0.0

    mapper = LiveFactoryMapper(
        xmin=xmin, xmax=xmax, ymin=ymin, ymax=ymax,
        res_2d=cfg["res_2d"], voxel_3d=cfg["voxel_3d"], max_display_pts=14000,
    )
    colorbar = _make_colorbar()
    center_3d = np.array([(xmin + xmax) * 0.5, (ymin + ymax) * 0.5, z_floor + 1.0], dtype=np.float32)
    cam_dist_3d = span_max * 1.12
    focal_3d = 460.0

    x, y, z_base, yaw = dock_xy[0], dock_xy[1], z_floor + BASE_SPIKE_HEIGHT_M, dock_yaw
    q_cur = SIT_POSE_REV3.copy()
    cycle = 0.0
    dt = 1.0 / 30.0
    frame = 0
    rec_frames = 0
    sweep_count = 0
    last_scan_pos = (-999.0, -999.0, -999.0)
    last_hits_w = np.zeros((0, 3), dtype=np.float32)
    cached_pts = np.zeros((0, 3), dtype=np.float32)
    cached_cols = np.zeros((0, 3), dtype=np.float32)
    trail_pts: list[tuple[float, float]] = []
    planned_pts: list[tuple[float, float]] = list(mapping_route)
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Seated flush at Charging Dock"
    is_nav_phase = False
    preview_saved = False

    cam_eye = np.array([
        x - math.cos(yaw) * cfg["cam_dist"],
        y - math.sin(yaw) * cfg["cam_dist"],
        z_floor + cfg["cam_z"],
    ], dtype=np.float64)
    cam_tgt = np.array([x, y, z_floor + 0.25], dtype=np.float64)

    def apply_pose(rx, ry, rz_base, ryaw, q18):
        z_root = rz_base - fp_offset
        follow_light_op.Set(Gf.Vec3d(float(rx), float(ry), float(z_floor + 1.05)))
        robot.set_world_pose(position=np.array([rx, ry, z_root], dtype=np.float32), orientation=_yaw_to_quat_wxyz(ryaw))
        robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        full_q = np.zeros(len(dof_names), dtype=np.float32)
        for jn, v in zip(REV3_JOINTS, q18):
            if jn in dof_idx:
                full_q[dof_idx[jn]] = float(v)
        robot.set_joint_positions(full_q)
        robot.set_joint_velocities(np.zeros(len(dof_names), dtype=np.float32))

    def _auto_clear_camera(rx, ry, ryaw):
        """PhysX ray-checked trailing 3/4 interior camera — zero wall/rack/desk clipping!"""
        cd = float(cfg["cam_dist"])
        cz = float(cfg["cam_z"])
        # Trailing offset slightly angled to show both robot legs & forward scene
        desired = np.array([
            rx - math.cos(ryaw + 0.28) * cd,
            ry - math.sin(ryaw + 0.28) * cd,
            z_floor + cz,
        ], dtype=np.float64)
        orig = np.array([rx, ry, z_floor + 0.36], dtype=np.float64)
        vec = desired - orig
        vlen = float(np.linalg.norm(vec))
        if vlen > 0.2:
            d = vec / vlen
            h = physx_query.raycast_closest(
                carb.Float3(float(orig[0] + 0.35 * d[0]), float(orig[1] + 0.35 * d[1]), float(orig[2] + 0.35 * d[2])),
                carb.Float3(float(d[0]), float(d[1]), float(d[2])),
                float(vlen - 0.15),
            )
            if h.get("hit"):
                cp = str(h.get("collision", ""))
                if not cp.startswith("/World/Hexapod") and not cp.startswith("/World/DockingStation"):
                    dist_hit = float(h.get("distance", vlen)) + 0.35
                    safe = max(1.0, dist_hit * 0.80)
                    desired = orig + d * safe
        return desired, np.array([rx, ry, z_floor + 0.24], dtype=np.float64)

    def _take_scan():
        nonlocal last_scan_pos, last_hits_w, cached_pts, cached_cols, sweep_count
        ox, oy, oz = float(x), float(y), float(z_base + 0.188755)
        hits = []
        for el in ms_elev:
            ce, se = float(math.cos(el)), float(math.sin(el))
            for az in ms_azim:
                a = float(yaw + az)
                dx, dy, dz = ce * math.cos(a), ce * math.sin(a), se
                h = physx_query.raycast_closest(
                    carb.Float3(ox + 0.44 * dx, oy + 0.44 * dy, oz + 0.44 * dz),
                    carb.Float3(dx, dy, dz),
                    ray_range,
                )
                if h.get("hit"):
                    cp = str(h.get("collision", ""))
                    if cp.startswith("/World/Hexapod") or cp.startswith("/World/DockingStation"):
                        continue
                    pos = h["position"]
                    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
                    if (z_floor + 0.08) <= pz <= (z_floor + cloud_z_max + 0.5) and (xmin + 0.15) <= px <= (xmax - 0.15) and (ymin + 0.15) <= py <= (ymax - 0.15):
                        hits.append((px, py, pz))
        if hits:
            pts_w = np.array(hits, dtype=np.float32)
            last_hits_w = pts_w
            sweep_count += 1
            mapper.integrate_scan(pts_w, (ox, oy))
        last_scan_pos = (x, y, yaw)
        if mapper.dirty:
            pts, cols = mapper.get_display_cloud(z_min=z_floor + 0.18, z_max=z_floor + cloud_z_max)
            cached_pts, cached_cols = pts, cols
            if len(pts) > 0:
                pc_prim.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
                pc_color_pv.Set([Gf.Vec3f(float(c[0]), float(c[1]), float(c[2])) for c in cols])
            mapper.dirty = False

    def _render_3d_panel(az: float, el: float) -> np.ndarray:
        img = np.full((RIGHT_H, RIGHT_W, 3), (24, 17, 11), dtype=np.uint8)
        # Subtle floor grid
        for gx in np.linspace(xmin + 0.4, xmax - 0.4, 7):
            sx, sy, _, v = _project_3d(np.array([[gx, ymin + 0.4, z_floor], [gx, ymax - 0.4, z_floor]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
            if v.all():
                cv2.line(img, (int(sx[0]), int(sy[0])), (int(sx[1]), int(sy[1])), (44, 34, 24), 1, cv2.LINE_AA)
        for gy in np.linspace(ymin + 0.4, ymax - 0.4, 7):
            sx, sy, _, v = _project_3d(np.array([[xmin + 0.4, gy, z_floor], [xmax - 0.4, gy, z_floor]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
            if v.all():
                cv2.line(img, (int(sx[0]), int(sy[0])), (int(sx[1]), int(sy[1])), (44, 34, 24), 1, cv2.LINE_AA)

        # Planned route (cyan) & trail (amber)
        if len(planned_pts) >= 2:
            pa = np.array([[px, py, z_floor + 0.06] for px, py in planned_pts], dtype=np.float32)
            psx, psy, _, pv = _project_3d(pa, center_3d, az, el, cam_dist_3d, focal_3d)
            poly = np.array([[int(psx[k]), int(psy[k])] for k in range(len(pa)) if pv[k]], dtype=np.int32)
            if len(poly) >= 2:
                cv2.polylines(img, [poly], False, (255, 220, 40) if is_nav_phase else (130, 110, 80), 2 if is_nav_phase else 1, cv2.LINE_AA)
        if len(trail_pts) >= 2:
            ta = np.array([[tx, ty, z_floor + 0.09] for tx, ty in trail_pts[::2]], dtype=np.float32)
            tsx, tsy, _, tv = _project_3d(ta, center_3d, az, el, cam_dist_3d, focal_3d)
            poly = np.array([[int(tsx[k]), int(tsy[k])] for k in range(len(ta)) if tv[k]], dtype=np.int32)
            if len(poly) >= 2:
                cv2.polylines(img, [poly], False, (0, 195, 255), 2, cv2.LINE_AA)

        # Depth-sorted height-colored 3D voxels
        if len(cached_pts) > 0:
            sx, sy, zc, val = _project_3d(cached_pts, center_3d, az, el, cam_dist_3d, focal_3d)
            ok = val & (sx >= 1) & (sx < RIGHT_W - 2) & (sy >= 30) & (sy < RIGHT_H - 2)
            if np.any(ok):
                sxi = sx[ok].astype(np.int32); syi = sy[ok].astype(np.int32); zci = zc[ok]
                ci = cached_cols[ok]
                bgr = np.empty((len(sxi), 3), dtype=np.uint8)
                bgr[:, 0] = np.clip(ci[:, 2] * 255.0, 0, 255).astype(np.uint8)
                bgr[:, 1] = np.clip(ci[:, 1] * 255.0, 0, 255).astype(np.uint8)
                bgr[:, 2] = np.clip(ci[:, 0] * 255.0, 0, 255).astype(np.uint8)
                ord_i = np.argsort(-zci)
                sxi, syi, bgr = sxi[ord_i], syi[ord_i], bgr[ord_i]
                img[syi, sxi] = bgr
                img[syi, sxi + 1] = bgr
                img[syi + 1, sxi] = bgr

        # Live laser fan rays
        oz = float(z_base + 0.188755)
        osx, osy, _, ov = _project_3d(np.array([[x, y, oz]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
        if len(last_hits_w) > 0 and ov[0] and ("MISSION COMPLETE" not in phase_str):
            sub = last_hits_w[:: max(1, len(last_hits_w) // 34)]
            hsx, hsy, _, hv = _project_3d(sub, center_3d, az, el, cam_dist_3d, focal_3d)
            rl = img.copy()
            po = (int(osx[0]), int(osy[0]))
            for k in range(len(sub)):
                if hv[k]:
                    cv2.line(rl, po, (int(hsx[k]), int(hsy[k])), (110, 255, 130), 1, cv2.LINE_AA)
            cv2.addWeighted(rl, 0.30, img, 0.70, 0, img)

        # Dock & Robot
        dsx, dsy, _, dv = _project_3d(np.array([[dock_xy[0], dock_xy[1], z_floor + 0.14]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
        if dv[0]:
            cv2.circle(img, (int(dsx[0]), int(dsy[0])), 5, (220, 70, 255), -1, cv2.LINE_AA)
        if ov[0]:
            cv2.circle(img, (int(osx[0]), int(osy[0])), 5, (80, 255, 100), -1, cv2.LINE_AA)

        cv2.rectangle(img, (0, 0), (RIGHT_W, 28), (26, 20, 14), -1)
        cv2.line(img, (0, 28), (RIGHT_W, 28), (90, 175, 220), 1)
        cv2.putText(img, "LIVE 3D POINT CLOUD (SICK multiScan136)", (12, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (125, 227, 255), 1, cv2.LINE_AA)
        cv2.putText(img, f"{len(mapper.voxels):,} voxels", (RIGHT_W - 115, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (120, 255, 170), 1, cv2.LINE_AA)
        img[RIGHT_H - 22:RIGHT_H - 22 + colorbar.shape[0], 12:12 + colorbar.shape[1]] = colorbar
        cv2.putText(img, f"az {math.degrees(az):+.0f} deg", (RIGHT_W - 88, RIGHT_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (170, 190, 210), 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (RIGHT_W - 1, RIGHT_H - 1), (70, 95, 120), 1)
        return img

    def _render_2d_panel() -> np.ndarray:
        img = np.full((RIGHT_H, RIGHT_W, 3), (24, 17, 11), dtype=np.uint8)
        cv2.rectangle(img, (0, 0), (RIGHT_W, 28), (26, 20, 14), -1)
        cv2.line(img, (0, 28), (RIGHT_W, 28), (90, 175, 220), 1)
        cov = mapper.coverage_pct()
        cv2.putText(img, f"LIVE 2D MAP & A* NAV ({cfg['res_2d']:.2f} m/px)", (12, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (125, 227, 255), 1, cv2.LINE_AA)
        cv2.putText(img, f"{cov:5.1f}% mapped", (RIGHT_W - 115, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (120, 255, 170), 1, cv2.LINE_AA)

        # Fit occupancy grid crisply inside left 256x278 box maintaining exact aspect!
        H, W = mapper.H, mapper.W
        scale = min(252.0 / W, 276.0 / H)
        mw, mh = max(1, int(round(W * scale))), max(1, int(round(H * scale)))
        mx0 = 16 + (252 - mw) // 2
        my0 = 38 + (276 - mh) // 2
        mm = np.full((H, W, 3), (44, 34, 26), dtype=np.uint8)
        mm[mapper.occ_grid == 0] = (96, 78, 58)
        mm[mapper.occ_grid == 100] = (255, 236, 130)
        img[my0:my0 + mh, mx0:mx0 + mw] = cv2.resize(mm, (mw, mh), interpolation=cv2.INTER_NEAREST)

        def w2p(wx: float, wy: float):
            r, c = mapper.w2rc(wx, wy)
            return mx0 + int(round((c + 0.5) * scale)), my0 + int(round((r + 0.5) * scale))

        if len(planned_pts) >= 2:
            poly = np.array([w2p(px, py) for px, py in planned_pts], dtype=np.int32)
            cv2.polylines(img, [poly], False, (255, 220, 30) if is_nav_phase else (130, 145, 165), 2 if is_nav_phase else 1, cv2.LINE_AA)
        if len(trail_pts) >= 2:
            poly = np.array([w2p(tx, ty) for tx, ty in trail_pts[::2]], dtype=np.int32)
            cv2.polylines(img, [poly], False, (0, 195, 255), 2, cv2.LINE_AA)
        for idx, (wn, wx, wy, _, _) in enumerate(waypoints[:-1]):
            wp = w2p(wx, wy)
            col = (220, 70, 255) if idx == 0 else (60, 255, 130)
            cv2.circle(img, wp, 4, col, -1, cv2.LINE_AA)
        rp = w2p(x, y)
        cv2.arrowedLine(img, rp, w2p(x + 0.9 * math.cos(yaw), y + 0.9 * math.sin(yaw)), (100, 255, 110), 2, cv2.LINE_AA, tipLength=0.4)
        cv2.circle(img, rp, 4, (80, 255, 100), -1, cv2.LINE_AA)
        cv2.rectangle(img, (mx0, my0), (mx0 + mw, my0 + mh), (100, 130, 155), 1)

        # Right-side clean telemetry dashboard
        dx = 282
        dw = RIGHT_W - dx - 14
        cv2.putText(img, phase_str, (dx, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (125, 227, 255), 2, cv2.LINE_AA)
        cv2.putText(img, task_str[:38], (dx, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (235, 240, 245), 1, cv2.LINE_AA)
        cv2.putText(img, f"Map Coverage: {cov:5.1f}%", (dx, 106), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (130, 255, 175), 1, cv2.LINE_AA)
        cv2.rectangle(img, (dx, 114), (dx + dw, 128), (48, 38, 28), -1)
        fw = int(round(dw * max(0.0, min(1.0, cov / 100.0))))
        if fw > 0:
            cv2.rectangle(img, (dx, 114), (dx + fw, 128), (110, 235, 130), -1)
        cv2.rectangle(img, (dx, 114), (dx + dw, 128), (115, 150, 175), 1)

        rows = [
            ("3D Voxels:", f"{len(mapper.voxels):,}", (125, 227, 255)),
            ("Scan Sweeps:", f"#{sweep_count}  ({len(last_hits_w):,} pts)", (140, 255, 175)),
            ("Robot Pose:", f"({x:+.2f}, {y:+.2f}) m", (225, 220, 210)),
            ("Yaw / Tibia:", f"{math.degrees(yaw)%360:3.0f} deg | {math.degrees(q_cur[2]):+5.1f} deg", (225, 220, 210)),
            ("Body Z:", f"{(z_base - z_floor)*1000:5.1f} mm", (225, 220, 210)),
        ]
        ry = 158
        for lbl, val, col in rows:
            cv2.putText(img, lbl, (dx, ry), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (165, 180, 198), 1, cv2.LINE_AA)
            cv2.putText(img, val, (dx + 96, ry), cv2.FONT_HERSHEY_SIMPLEX, 0.35, col, 1, cv2.LINE_AA)
            ry += 22

        cv2.line(img, (dx, 266), (dx + dw, 266), (65, 82, 102), 1)
        legend = [((255, 236, 130), "Wall"), ((255, 220, 30), "A* Path"), ((0, 195, 255), "Trail"), ((220, 70, 255), "Dock")]
        for i, (bgr, txt) in enumerate(legend):
            lx = dx + i * 76
            cv2.rectangle(img, (lx, 278), (lx + 10, 288), bgr, -1)
            cv2.putText(img, txt, (lx + 14, 287), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (210, 222, 235), 1, cv2.LINE_AA)
        cv2.putText(img, f"Saved: {args.env}_map.{{pgm,yaml}} + .ply", (dx, 312), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (160, 180, 200), 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (RIGHT_W - 1, RIGHT_H - 1), (70, 95, 120), 1)
        return img

    def _compose_frame(rgba: np.ndarray) -> np.ndarray:
        t_vid = rec_frames / 15.0
        az = -0.80 + 0.45 * math.sin(t_vid * 0.22)
        canvas = np.full((CANVAS_H, CANVAS_W, 3), (22, 16, 11), dtype=np.uint8)
        cv2.putText(canvas, f"NVIDIA ISAAC SIM 4.5  |  {cfg['title']}  |  Hexapod REV 3.0", (14, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (125, 227, 255), 2, cv2.LINE_AA)
        cv2.line(canvas, (0, TOP_H - 1), (CANVAS_W, TOP_H - 1), (75, 130, 170), 1)
        cv2.putText(canvas, "Autonomous Mapping (SICK multiScan136)  ->  Live 3D Point Cloud + 2D Map  ->  Inflated A* Waypoint Navigation + Gestures + Docking", (14, CANVAS_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (186, 202, 220), 1, cv2.LINE_AA)
        left_bgr = cv2.cvtColor(rgba[:, :, :3], cv2.COLOR_RGB2BGR)
        canvas[TOP_H:TOP_H + LEFT_H, :LEFT_W] = left_bgr
        roi = canvas[TOP_H + 10:TOP_H + 38, 10:330]
        ov = roi.copy(); cv2.rectangle(ov, (0, 0), (320, 28), (16, 22, 32), -1)
        cv2.addWeighted(ov, 0.78, roi, 0.22, 0, roi)
        cv2.rectangle(canvas, (10, TOP_H + 10), (330, TOP_H + 38), (105, 210, 255), 1)
        cv2.putText(canvas, f"ISAAC LIVE | {phase_str}", (18, TOP_H + 29), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (125, 227, 255), 1, cv2.LINE_AA)
        cv2.rectangle(canvas, (0, TOP_H), (LEFT_W - 1, TOP_H + LEFT_H - 1), (70, 95, 120), 1)
        canvas[TOP_H:TOP_H + RIGHT_H, LEFT_W:CANVAS_W] = _render_3d_panel(az, 0.56)
        canvas[TOP_H + RIGHT_H:TOP_H + LEFT_H, LEFT_W:CANVAS_W] = _render_2d_panel()
        return canvas

    def tick(steps=1, record_trail=False):
        nonlocal frame, rec_frames, preview_saved, cam_eye, cam_tgt
        for _ in range(steps):
            if not sim_app.is_running():
                return False
            apply_pose(x, y, z_base, yaw, q_cur)
            if record_trail and (frame % 4 == 0):
                trail_pts.append((x, y))
                if len(trail_pts) > 900:
                    del trail_pts[0]
            frame += 1
            ge, gt = _auto_clear_camera(x, y, yaw)
            cam_eye = cam_eye + 0.09 * (ge - cam_eye)
            cam_tgt = cam_tgt + 0.16 * (gt - cam_tgt)
            set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
            world.step(render=True)
            moved = math.hypot(x - last_scan_pos[0], y - last_scan_pos[1])
            turned = abs(((yaw - last_scan_pos[2] + math.pi) % (2.0 * math.pi)) - math.pi)
            if ("MISSION COMPLETE" not in phase_str) and (moved >= 0.65 or turned >= 0.45):
                _take_scan()
            if ff_proc is not None and (frame % 4 == 0):
                rgba = rgb_annot.get_data()
                if rgba is not None and rgba.ndim == 3 and rgba.shape[0] == LEFT_H:
                    cb = _compose_frame(np.asarray(rgba))
                    ff_proc.stdin.write(cb.tobytes())
                    rec_frames += 1
                    if args.preview_png and (not preview_saved) and is_nav_phase and rec_frames > 140:
                        cv2.imwrite(args.preview_png, cb)
                        preview_saved = True
                        print(f"[multienv] Saved preview -> {args.preview_png}", flush=True)
        return True

    def drive_pose_seq(dur_s: float, fn):
        nonlocal q_cur, z_base
        n = max(1, int(round(dur_s / dt)))
        for k in range(n):
            q, zb = fn(k / float(max(1, n - 1)), k * dt)
            q_cur = q
            z_base = z_floor + zb
            if not tick(1):
                return False
        return True

    def spin_360(dur_s: float = 3.2):
        nonlocal yaw, q_cur, cycle
        y0 = yaw
        n = max(1, int(round(dur_s / dt)))
        for k in range(n):
            yaw = y0 + 2.0 * math.pi * quintic_scurve(k / float(max(1, n - 1)))
            cycle = (cycle + dt * 1.6) % 1.0
            q_cur = bob_free_wave(0.0, 0.0, 1.0, cycle, swing_h=0.040)
            if not tick(1):
                return False
        return True

    def drive_along(pts_xy, speed_m_s: float):
        nonlocal x, y, z_base, yaw, q_cur, cycle
        cycle_hz = max(1.2, min(2.5, speed_m_s / 0.24))
        idx = 1
        while idx < len(pts_xy) and sim_app.is_running():
            tx, ty = pts_xy[idx]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist < 0.20:
                idx += 1
                continue
            tyaw = math.atan2(dy, dx)
            err = ((tyaw - yaw + math.pi) % (2.0 * math.pi)) - math.pi
            max_dy = 1.9 * dt
            yaw += max(-max_dy, min(max_dy, err))
            if abs(err) < 0.60:
                step = min(dist, speed_m_s * dt)
                x += math.cos(yaw) * step
                y += math.sin(yaw) * step
            z_base = z_floor + STAND_HEIGHT_M
            cycle = (cycle + dt * cycle_hz) % 1.0
            q_cur = bob_free_wave(1.0 if abs(err) < 0.60 else 0.0, 0.0, max(-1.0, min(1.0, err * 1.4)), cycle, swing_h=0.044)
            if not tick(1, record_trail=True):
                return False
        return True

    apply_pose(x, y, z_base, yaw, q_cur)
    set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
    for _ in range(8):
        world.step(render=True)

    t0 = time.time()
    print(f"[multienv] === {args.env.upper()} PHASE 1: DOCK BOOT & 360 SCAN ===", flush=True)
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Flush 11-spike sit -> Stand -> 360 scan"
    drive_pose_seq(1.2, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))
    _take_scan()
    drive_pose_seq(2.2, lambda p, t: sit_to_stand_pose(p))
    spin_360(3.2)

    print(f"[multienv] === {args.env.upper()} PHASE 2: AUTONOMOUS MAPPING ===", flush=True)
    phase_str = "PHASE 2: AUTO MAPPING"
    task_str = f"Mapping {args.env} with SICK multiScan136"
    drive_along(mapping_route, speed_m_s=args.nav_speed)
    pgm_p, yaml_p, ply_p = _save_env_outputs(mapper, args.maps_dir, args.env, z_floor + 0.18, z_floor + cloud_z_max)
    print(f"[multienv] SAVED MAP: {pgm_p}, {ply_p} ({len(mapper.voxels):,} voxels, {mapper.coverage_pct():.1f}% cov)", flush=True)

    print(f"[multienv] === {args.env.upper()} PHASE 3: A* WAYPOINT NAV ===", flush=True)
    phase_str = "PHASE 3: AUTO A* NAV"
    is_nav_phase = True
    trail_pts.clear()
    astar_legs = []
    full_astar = []
    for i in range(len(waypoints) - 1):
        p0 = (waypoints[i][1], waypoints[i][2])
        p1 = (waypoints[i + 1][1], waypoints[i + 1][2])
        seg = mapper.plan_astar(p0, p1, inflate_m=float(cfg["inflate_m"]), step_stride=2)
        astar_legs.append(seg)
        full_astar.extend(seg)
    planned_pts = full_astar

    for i, seg in enumerate(astar_legs):
        if not sim_app.is_running():
            break
        wname, wx, wy, tid, desc = waypoints[i + 1]
        task_str = f"A* -> {wname} ({wx:.1f}, {wy:.1f})"
        print(f"[multienv] A* -> {wname}", flush=True)
        drive_along(seg, speed_m_s=args.nav_speed)
        task_str = desc
        if tid == "wave_right":
            drive_pose_seq(2.4, lambda p, t: (gesture_wave_right(t, 2.4), STAND_HEIGHT_M))
        elif tid == "sit_double_wave":
            drive_pose_seq(2.0, lambda p, t: stand_to_sit_pose(p))
            drive_pose_seq(2.4, lambda p, t: (gesture_sit_double_wave(t, 2.4), BASE_SPIKE_HEIGHT_M))
            drive_pose_seq(2.0, lambda p, t: (gesture_sit_clap(t, 2.0), BASE_SPIKE_HEIGHT_M))
            drive_pose_seq(2.0, lambda p, t: sit_to_stand_pose(p))
        elif tid == "salute_scan":
            drive_pose_seq(2.2, lambda p, t: (gesture_salute_right(t, 2.2), STAND_HEIGHT_M))
            spin_360(2.6)
        elif tid == "inspect":
            spin_360(2.4)
        elif tid == "dock_finish":
            y_start = yaw
            d_yaw = ((dock_yaw - y_start + math.pi) % (2.0 * math.pi)) - math.pi
            nt = max(1, int(round(max(0.8, abs(d_yaw) / 1.4) / dt)))
            for k in range(nt):
                yaw = y_start + d_yaw * quintic_scurve(k / float(max(1, nt - 1)))
                cycle = (cycle + dt * 1.6) % 1.0
                q_cur = bob_free_wave(0.0, 0.0, 1.0 if d_yaw >= 0 else -1.0, cycle, swing_h=0.036)
                tick(1)
            yaw = dock_yaw
            drive_pose_seq(2.2, lambda p, t: stand_to_sit_pose(p))
            drive_pose_seq(1.8, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))

    _save_env_outputs(mapper, args.maps_dir, args.env, z_floor + 0.18, z_floor + cloud_z_max)
    phase_str = "MISSION COMPLETE"
    task_str = f"Docked! {len(mapper.voxels):,} voxels ({mapper.coverage_pct():.1f}%)"
    tick(16)

    if args.overlay_png:
        H, W = mapper.H, mapper.W
        S = max(3, min(6, int(680 / max(H, W))))
        ov_c = np.full((H * S, W * S, 3), (38, 30, 24), dtype=np.uint8)
        fm = cv2.resize((mapper.occ_grid == 0).astype(np.uint8), (W * S, H * S), interpolation=cv2.INTER_NEAREST)
        om = cv2.resize((mapper.occ_grid == 100).astype(np.uint8), (W * S, H * S), interpolation=cv2.INTER_NEAREST)
        ov_c[fm > 0] = (72, 62, 50)
        ov_c[om > 0] = (230, 235, 245)
        pts, cols = mapper.get_display_cloud(z_min=z_floor + 0.18, z_max=z_floor + cloud_z_max)
        for (px, py, pz), (cr, cg, cb) in zip(pts, cols):
            r, c = mapper.w2rc(float(px), float(py))
            cv2.circle(ov_c, (c * S, r * S), 1, (int(cb * 255), int(cg * 255), int(cr * 255)), -1)
        poly = np.array([[mapper.w2rc(px, py)[1] * S, mapper.w2rc(px, py)[0] * S] for px, py in planned_pts], dtype=np.int32)
        if len(poly) >= 2:
            cv2.polylines(ov_c, [poly], False, (255, 215, 0), 3, cv2.LINE_AA)
        for idx, (wn, wx, wy, _, _) in enumerate(waypoints[:-1]):
            r, c = mapper.w2rc(wx, wy)
            col = (210, 70, 255) if idx == 0 else (50, 255, 130)
            cv2.circle(ov_c, (c * S, r * S), 8, col, -1, cv2.LINE_AA)
            tx = max(8, min(W * S - 150, c * S + 10))
            cv2.putText(ov_c, wn, (tx, max(20, r * S + 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (16, 22, 32), 4, cv2.LINE_AA)
            cv2.putText(ov_c, wn, (tx, max(20, r * S + 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        out_img = np.full((ov_c.shape[0] + 60, max(660, ov_c.shape[1]), 3), (13, 19, 28), dtype=np.uint8)
        ox0 = (out_img.shape[1] - ov_c.shape[1]) // 2
        out_img[60:, ox0:ox0 + ov_c.shape[1]] = ov_c
        cv2.putText(out_img, f"Isaac Sim 4.5 - {cfg['title']}", (14, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (125, 227, 255), 2, cv2.LINE_AA)
        cv2.putText(out_img, f"{len(mapper.voxels):,} 3D voxels | {cfg['res_2d']:.2f} m/px | {mapper.coverage_pct():.1f}% mapped | Inflated A* Loop", (14, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (184, 199, 220), 1, cv2.LINE_AA)
        Path(args.overlay_png).parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(args.overlay_png, out_img)
        print(f"[multienv] Saved overlay -> {args.overlay_png}", flush=True)

    if ff_proc is not None:
        ff_proc.stdin.close()
        ff_proc.wait(timeout=20)
        mb = Path(args.record_mp4).stat().st_size / (1024 * 1024)
        print(f"[multienv] DONE {args.env} in {time.time() - t0:.1f}s -> {args.record_mp4} ({rec_frames} frames, {rec_frames/15.0:.1f}s, {mb:.2f} MB)", flush=True)
    sim_app.close()


if __name__ == "__main__":
    main()
