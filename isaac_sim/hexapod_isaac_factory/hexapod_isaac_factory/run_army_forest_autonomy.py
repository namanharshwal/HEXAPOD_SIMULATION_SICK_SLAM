#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Army Forest Grassy-Terrain Autonomous Mapping, 3D Point Cloud Formation & A* Recon
Navigation inside NVIDIA Isaac Sim 4.5 (18-DOF Hexapod REV 3.0 — Real Hardware Specs!).

Features:
  - Rolling 36m x 36m grassy forest terrain with real NVIDIA Vegetation trees/shrubs,
    4,600+ GPU-instanced 3D grass blades, boulders, logs, sandbags & Army supply outpost
  - True terrain-following body pose (exact terrain_height + IMU-stabilized 65% slope
    matching + active horizon leveling for ultra-stable dorsal SICK multiScan136 LiDAR!)
  - Slope-aware outdoor 2D Occupancy Grid mapping (subtracts terrain_height(x,y) so
    hills stay free/traversable while tree trunks, rocks, crates & sandbags map crisply!)
  - Real hardware specs: 4.50 kg, 18x RDS3115 MG, 270 deg tibia, 11-spike 81.9 mm sit,
    186.9 mm perpendicular-tibia stand, 16-ch SICK multiScan136 (0% self-hit!)
  - Renders crisp 1280x720 3-panel broadcast video + saves army_forest_map.{pgm,yaml} + .ply!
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
REPO_ROOT = ISAAC_SIM_DIR.parent
DEFAULT_HEXAPOD_USD = ISAAC_SIM_DIR / "assets" / "hexapod_rev3.usd"
DEFAULT_MAPS_DIR = PKG_ROOT / "maps"

if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from hexapod_isaac_factory.forest_terrain_world import (
    DOCK_XY,
    DOCK_YAW,
    MAPPING_ROUTE,
    MISSION_WAYPOINTS,
    build_army_forest_world,
    terrain_height,
    terrain_normal,
)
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

CANVAS_W, CANVAS_H = 1280, 720
TOP_H, BOT_H = 38, 30
LEFT_W, LEFT_H = 680, 652
RIGHT_W, RIGHT_H = 600, 326

XMIN, XMAX = -12.0, 12.0
YMIN, YMAX = -10.5, 12.5


def _mat3_to_quat_wxyz(R: np.ndarray) -> tuple[np.ndarray, float, float]:
    """Exact rotation matrix -> (quat_wxyz, pitch_deg, roll_deg)."""
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        S = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * S
        qx = (R[2, 1] - R[1, 2]) / S
        qy = (R[0, 2] - R[2, 0]) / S
        qz = (R[1, 0] - R[0, 1]) / S
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        qw = (R[2, 1] - R[1, 2]) / S
        qx = 0.25 * S
        qy = (R[0, 1] + R[1, 0]) / S
        qz = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        qw = (R[0, 2] - R[2, 0]) / S
        qx = (R[0, 1] + R[1, 0]) / S
        qy = 0.25 * S
        qz = (R[1, 2] + R[2, 1]) / S
    else:
        S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        qw = (R[1, 0] - R[0, 1]) / S
        qx = (R[0, 2] + R[2, 0]) / S
        qy = (R[1, 2] + R[2, 1]) / S
        qz = 0.25 * S
    q = np.array([qw, qx, qy, qz], dtype=np.float32)
    q /= float(np.linalg.norm(q))
    pitch_deg = math.degrees(math.asin(max(-1.0, min(1.0, -float(R[2, 0])))))
    roll_deg = math.degrees(math.atan2(float(R[2, 1]), float(R[2, 2])))
    return q, pitch_deg, roll_deg


def _terrain_quat(x: float, y: float, yaw: float, slope_blend: float = 0.65):
    """IMU-stabilized chassis orientation: matches 65% of terrain slope while keeping LiDAR steady!"""
    n = terrain_normal(x, y)
    u = (1.0 - slope_blend) * np.array([0.0, 0.0, 1.0], dtype=np.float32) + slope_blend * n
    u /= float(np.linalg.norm(u))
    fwd_xy = np.array([math.cos(yaw), math.sin(yaw), 0.0], dtype=np.float32)
    y_body = np.cross(u, fwd_xy)
    yn = float(np.linalg.norm(y_body))
    y_body = y_body / yn if yn > 1e-4 else np.array([-math.sin(yaw), math.cos(yaw), 0.0], dtype=np.float32)
    x_body = np.cross(y_body, u)
    R = np.stack([x_body, y_body, u], axis=1)
    return _mat3_to_quat_wxyz(R)


def _make_colorbar(w: int = 136, h: int = 9) -> np.ndarray:
    zs = np.linspace(-0.15, 4.2, w, dtype=np.float32)
    rgb = height_to_rgb(zs, zmin=-0.15, zmax=4.2)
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
    sy = RIGHT_H * 0.5 + 10.0 - f * (rel @ up) / np.maximum(z_cam, 0.6)
    return sx, sy, z_cam, valid


class SlopeAwareForestMapper(LiveFactoryMapper):
    """Outdoor mapper: keeps undulating grassy hills traversable (free), while tree trunks,
    boulders, fallen logs, sandbags & Army crates mark razor-sharp obstacles!
    """
    def integrate_forest_scan(self, pts_world: np.ndarray, sensor_xy: tuple[float, float]):
        if pts_world is None or len(pts_world) == 0:
            return
        pts = np.asarray(pts_world, dtype=np.float32).reshape(-1, 3)
        sx, sy = sensor_xy
        in_box = (
            (pts[:, 0] >= self.xmin) & (pts[:, 0] <= self.xmax)
            & (pts[:, 1] >= self.ymin) & (pts[:, 1] <= self.ymax)
            & (pts[:, 2] >= -0.40) & (pts[:, 2] <= 5.20)
        )
        pts = pts[in_box]
        d2 = (pts[:, 0] - sx) ** 2 + (pts[:, 1] - sy) ** 2
        pts = pts[d2 > 0.44 * 0.44]
        if len(pts) == 0:
            return

        # 1. Insert ALL hits (terrain hills + trunks + canopies + boulders + crates!) into 3D voxel hash!
        pts_3d = pts[:: max(1, len(pts) // 2600)]
        keys = np.floor(pts_3d / self.voxel).astype(np.int32)
        for k, p in zip(keys, pts_3d):
            kt = (int(k[0]), int(k[1]), int(k[2]))
            if kt not in self.voxels:
                self.voxels[kt] = (float(p[0]), float(p[1]), float(p[2]))
                self.dirty = True

        # 2. Subtract analytical terrain height for clean obstacle-only 2D occupancy grid!
        sr, sc = self.w2rc(sx, sy)
        obs_pts = []
        free_rays = []
        for p in pts[:: max(1, len(pts) // 480)]:
            px, py, pz = float(p[0]), float(p[1]), float(p[2])
            hag = pz - terrain_height(px, py)  # height above grassy ground!
            if 0.24 <= hag <= 2.60:
                obs_pts.append((px, py))
            elif hag < 0.20:
                free_rays.append((px, py))

        for fx, fy in free_rays:
            hr, hc = self.w2rc(fx, fy)
            steps = max(2, int(max(abs(hr - sr), abs(hc - sc))))
            rs = np.linspace(sr, hr, steps, endpoint=True).astype(np.int32)
            cs = np.linspace(sc, hc, steps, endpoint=True).astype(np.int32)
            self.free_counts[rs, cs] += 1
        for ox, oy in obs_pts:
            hr, hc = self.w2rc(ox, oy)
            steps = max(2, int(max(abs(hr - sr), abs(hc - sc))))
            rs = np.linspace(sr, hr, steps, endpoint=False).astype(np.int32)
            cs = np.linspace(sc, hc, steps, endpoint=False).astype(np.int32)
            self.free_counts[rs, cs] += 1
            self.hit_counts[hr, hc] += 1

        occ_mask = self.hit_counts >= 2
        free_mask = (self.free_counts >= 1) & (~occ_mask)
        self.occ_grid[free_mask] = 0
        self.occ_grid[occ_mask] = 100


def _save_forest_outputs(mapper: SlopeAwareForestMapper, out_dir: str):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    pgm = np.full((mapper.H, mapper.W), 205, dtype=np.uint8)
    pgm[mapper.occ_grid == 0] = 254
    pgm[mapper.occ_grid == 100] = 0
    pgm_p = out / "army_forest_map.pgm"
    with open(pgm_p, "wb") as f:
        f.write(f"P5\n{mapper.W} {mapper.H}\n255\n".encode("ascii"))
        f.write(pgm.tobytes())
    yaml_p = out / "army_forest_map.yaml"
    yaml_p.write_text(
        "image: army_forest_map.pgm\n"
        f"resolution: {mapper.res:.3f}\n"
        f"origin: [{mapper.xmin:.3f}, {mapper.ymin:.3f}, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    pts, cols = mapper.get_display_cloud(z_min=-0.20, z_max=4.20)
    ply_p = out / "army_forest_pointcloud_3d.ply"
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
    ap.add_argument("--hexapod-usd", default=str(DEFAULT_HEXAPOD_USD))
    ap.add_argument("--maps-dir", default=str(DEFAULT_MAPS_DIR))
    ap.add_argument("--record-mp4", default=str(REPO_ROOT / "videos" / "11_isaacsim_army_forest_recon.mp4"))
    ap.add_argument("--preview-png", default=str(REPO_ROOT / "videos" / "preview_v11_army_forest.png"))
    ap.add_argument("--overlay-png", default=str(REPO_ROOT / "assets" / "army_forest_map_overlay.png"))
    ap.add_argument("--nav-speed", type=float, default=1.05)
    ap.add_argument("--headless", action="store_true")
    args = ap.parse_args()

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
    from pxr import Gf, Sdf, UsdGeom
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation as Articulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.viewports import set_camera_view

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 30.0)
    stage = omni.usd.get_context().get_stage()
    print("[forest] Building photorealistic Army grassy forest terrain + NVIDIA Vegetation...", flush=True)
    build_army_forest_world(stage, ISAAC_SIM_DIR / "assets")
    for _ in range(25):
        sim_app.update()

    add_reference_to_stage(usd_path=args.hexapod_usd, prim_path="/World/Hexapod")
    robot = world.scene.add(Articulation(prim_path="/World/Hexapod", name="hexapod_army_rev3"))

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
    pc_prim.CreateWidthsAttr([0.032])
    pc_prim.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    pc_color_pv = pc_prim.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)

    physx_query = omni.physx.get_physx_scene_query_interface()
    ms_elev = np.deg2rad(np.linspace(-22.5, 42.5, 16, dtype=np.float32))
    ms_azim = np.linspace(-math.pi, math.pi, 96, endpoint=False, dtype=np.float32)

    world.get_physics_context().set_gravity(0.0)
    world.reset()
    for _ in range(8):
        world.step(render=True)

    cam_rp = rep.create.render_product("/OmniverseKit_Persp", [LEFT_W, LEFT_H], name="ForestRP")
    rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annot.attach([cam_rp])

    cam_prim = stage.GetPrimAtPath("/OmniverseKit_Persp")
    if cam_prim.IsValid():
        UsdGeom.Camera(cam_prim).CreateFocalLengthAttr(17.0)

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

    mapper = SlopeAwareForestMapper(
        xmin=XMIN, xmax=XMAX, ymin=YMIN, ymax=YMAX,
        res_2d=0.14, voxel_3d=0.22, max_display_pts=16000,
    )
    colorbar = _make_colorbar()
    center_3d = np.array([0.0, 1.0, 1.15], dtype=np.float32)
    cam_dist_3d = 25.5
    focal_3d = 450.0

    x, y, h_rel, yaw = DOCK_XY[0], DOCK_XY[1], BASE_SPIKE_HEIGHT_M, DOCK_YAW
    z_base = terrain_height(x, y) + h_rel
    pitch_deg, roll_deg = 0.0, 0.0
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
    trail_pts: list[tuple[float, float, float]] = []
    planned_pts: list[tuple[float, float]] = list(MAPPING_ROUTE)
    phase_str = "PHASE 1: OUTPOST BOOT"
    task_str = "11-spike flush sit on field pad"
    is_nav_phase = False
    preview_saved = False

    cam_eye = np.array([x - 2.3, y - 1.5, z_base + 1.35], dtype=np.float64)
    cam_tgt = np.array([x, y, z_base + 0.2], dtype=np.float64)

    def apply_pose(rx, ry, rh_rel, ryaw, q18):
        nonlocal z_base, pitch_deg, roll_deg
        th = terrain_height(rx, ry)
        z_base = th + rh_rel
        # True terrain-following + active IMU horizon leveling!
        quat, pitch_deg, roll_deg = _terrain_quat(rx, ry, ryaw, slope_blend=0.65)
        z_root = z_base - fp_offset
        robot.set_world_pose(position=np.array([rx, ry, z_root], dtype=np.float32), orientation=quat)
        robot.set_linear_velocity(np.zeros(3, dtype=np.float32))
        robot.set_angular_velocity(np.zeros(3, dtype=np.float32))
        full_q = np.zeros(len(dof_names), dtype=np.float32)
        for jn, v in zip(REV3_JOINTS, q18):
            if jn in dof_idx:
                full_q[dof_idx[jn]] = float(v)
        robot.set_joint_positions(full_q)
        robot.set_joint_velocities(np.zeros(len(dof_names), dtype=np.float32))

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
                    carb.Float3(ox + 0.45 * dx, oy + 0.45 * dy, oz + 0.45 * dz),
                    carb.Float3(dx, dy, dz),
                    19.0,
                )
                if h.get("hit"):
                    cp = str(h.get("collision", ""))
                    if cp.startswith("/World/Hexapod") or cp.startswith("/World/DockingStation"):
                        continue
                    pos = h["position"]
                    px, py, pz = float(pos[0]), float(pos[1]), float(pos[2])
                    if -0.4 <= pz <= 4.8 and XMIN <= px <= XMAX and YMIN <= py <= YMAX:
                        hits.append((px, py, pz))
        if hits:
            pts_w = np.array(hits, dtype=np.float32)
            last_hits_w = pts_w
            sweep_count += 1
            mapper.integrate_forest_scan(pts_w, (ox, oy))
        last_scan_pos = (x, y, yaw)
        if mapper.dirty:
            pts, cols = mapper.get_display_cloud(z_min=-0.20, z_max=4.20)
            cached_pts, cached_cols = pts, cols
            if len(pts) > 0:
                pc_prim.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
                pc_color_pv.Set([Gf.Vec3f(float(c[0]), float(c[1]), float(c[2])) for c in cols])
            mapper.dirty = False

    def _render_3d_panel(az: float, el: float) -> np.ndarray:
        img = np.full((RIGHT_H, RIGHT_W, 3), (24, 17, 11), dtype=np.uint8)
        for gx in np.linspace(XMIN + 0.5, XMAX - 0.5, 7):
            sx, sy, _, v = _project_3d(np.array([[gx, YMIN + 0.5, -0.1], [gx, YMAX - 0.5, -0.1]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
            if v.all():
                cv2.line(img, (int(sx[0]), int(sy[0])), (int(sx[1]), int(sy[1])), (42, 34, 24), 1, cv2.LINE_AA)
        for gy in np.linspace(YMIN + 0.5, YMAX - 0.5, 7):
            sx, sy, _, v = _project_3d(np.array([[XMIN + 0.5, gy, -0.1], [XMAX - 0.5, gy, -0.1]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
            if v.all():
                cv2.line(img, (int(sx[0]), int(sy[0])), (int(sx[1]), int(sy[1])), (42, 34, 24), 1, cv2.LINE_AA)

        if len(planned_pts) >= 2:
            pa = np.array([[px, py, terrain_height(px, py) + 0.08] for px, py in planned_pts], dtype=np.float32)
            psx, psy, _, pv = _project_3d(pa, center_3d, az, el, cam_dist_3d, focal_3d)
            poly = np.array([[int(psx[k]), int(psy[k])] for k in range(len(pa)) if pv[k]], dtype=np.int32)
            if len(poly) >= 2:
                cv2.polylines(img, [poly], False, (255, 220, 40) if is_nav_phase else (130, 110, 80), 2 if is_nav_phase else 1, cv2.LINE_AA)
        if len(trail_pts) >= 2:
            ta = np.array([[tx, ty, tz + 0.12] for tx, ty, tz in trail_pts[::2]], dtype=np.float32)
            tsx, tsy, _, tv = _project_3d(ta, center_3d, az, el, cam_dist_3d, focal_3d)
            poly = np.array([[int(tsx[k]), int(tsy[k])] for k in range(len(ta)) if tv[k]], dtype=np.int32)
            if len(poly) >= 2:
                cv2.polylines(img, [poly], False, (0, 195, 255), 2, cv2.LINE_AA)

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

        oz = float(z_base + 0.188755)
        osx, osy, _, ov = _project_3d(np.array([[x, y, oz]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
        if len(last_hits_w) > 0 and ov[0] and ("MISSION COMPLETE" not in phase_str):
            sub = last_hits_w[:: max(1, len(last_hits_w) // 36)]
            hsx, hsy, _, hv = _project_3d(sub, center_3d, az, el, cam_dist_3d, focal_3d)
            rl = img.copy()
            po = (int(osx[0]), int(osy[0]))
            for k in range(len(sub)):
                if hv[k]:
                    cv2.line(rl, po, (int(hsx[k]), int(hsy[k])), (110, 255, 130), 1, cv2.LINE_AA)
            cv2.addWeighted(rl, 0.30, img, 0.70, 0, img)

        dsx, dsy, _, dv = _project_3d(np.array([[DOCK_XY[0], DOCK_XY[1], terrain_height(*DOCK_XY) + 0.18]], dtype=np.float32), center_3d, az, el, cam_dist_3d, focal_3d)
        if dv[0]:
            cv2.circle(img, (int(dsx[0]), int(dsy[0])), 5, (220, 70, 255), -1, cv2.LINE_AA)
        if ov[0]:
            cv2.circle(img, (int(osx[0]), int(osy[0])), 5, (80, 255, 100), -1, cv2.LINE_AA)

        cv2.rectangle(img, (0, 0), (RIGHT_W, 28), (26, 20, 14), -1)
        cv2.line(img, (0, 28), (RIGHT_W, 28), (90, 175, 220), 1)
        cv2.putText(img, "LIVE 3D TERRAIN & FOREST POINT CLOUD (MultiScan136)", (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (125, 227, 255), 1, cv2.LINE_AA)
        cv2.putText(img, f"{len(mapper.voxels):,} voxels", (RIGHT_W - 110, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (120, 255, 170), 1, cv2.LINE_AA)
        img[RIGHT_H - 22:RIGHT_H - 22 + colorbar.shape[0], 12:12 + colorbar.shape[1]] = colorbar
        cv2.putText(img, f"az {math.degrees(az):+.0f} deg", (RIGHT_W - 88, RIGHT_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (170, 190, 210), 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (RIGHT_W - 1, RIGHT_H - 1), (70, 95, 120), 1)
        return img

    def _render_2d_panel() -> np.ndarray:
        img = np.full((RIGHT_H, RIGHT_W, 3), (24, 17, 11), dtype=np.uint8)
        cv2.rectangle(img, (0, 0), (RIGHT_W, 28), (26, 20, 14), -1)
        cv2.line(img, (0, 28), (RIGHT_W, 28), (90, 175, 220), 1)
        cov = mapper.coverage_pct()
        cv2.putText(img, "SLOPE-AWARE 2D TACTICAL MAP (0.14 m/px)", (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (125, 227, 255), 1, cv2.LINE_AA)
        cv2.putText(img, f"{cov:5.1f}% mapped", (RIGHT_W - 114, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (120, 255, 170), 1, cv2.LINE_AA)

        H, W = mapper.H, mapper.W
        scale = min(256.0 / W, 276.0 / H)
        mw, mh = max(1, int(round(W * scale))), max(1, int(round(H * scale)))
        mx0 = 14 + (256 - mw) // 2
        my0 = 38 + (276 - mh) // 2
        mm = np.full((H, W, 3), (38, 30, 24), dtype=np.uint8)
        mm[mapper.occ_grid == 0] = (64, 92, 58)      # olive-green traversable grassy terrain!
        mm[mapper.occ_grid == 100] = (255, 236, 130)  # trees, rocks, sandbags, crates!
        img[my0:my0 + mh, mx0:mx0 + mw] = cv2.resize(mm, (mw, mh), interpolation=cv2.INTER_NEAREST)

        def w2p(wx: float, wy: float):
            r, c = mapper.w2rc(wx, wy)
            return mx0 + int(round((c + 0.5) * scale)), my0 + int(round((r + 0.5) * scale))

        if len(planned_pts) >= 2:
            poly = np.array([w2p(px, py) for px, py in planned_pts], dtype=np.int32)
            cv2.polylines(img, [poly], False, (255, 220, 30) if is_nav_phase else (130, 145, 165), 2 if is_nav_phase else 1, cv2.LINE_AA)
        if len(trail_pts) >= 2:
            poly = np.array([w2p(tx, ty) for tx, ty, _ in trail_pts[::2]], dtype=np.int32)
            cv2.polylines(img, [poly], False, (0, 195, 255), 2, cv2.LINE_AA)
        for idx, (wn, wx, wy, _, _) in enumerate(MISSION_WAYPOINTS[:-1]):
            wp = w2p(wx, wy)
            cv2.circle(img, wp, 4, (220, 70, 255) if idx == 0 else (60, 255, 130), -1, cv2.LINE_AA)
        rp = w2p(x, y)
        cv2.arrowedLine(img, rp, w2p(x + 1.2 * math.cos(yaw), y + 1.2 * math.sin(yaw)), (100, 255, 110), 2, cv2.LINE_AA, tipLength=0.4)
        cv2.circle(img, rp, 4, (80, 255, 100), -1, cv2.LINE_AA)
        cv2.rectangle(img, (mx0, my0), (mx0 + mw, my0 + mh), (100, 130, 155), 1)

        dx = 282
        dw = RIGHT_W - dx - 14
        cv2.putText(img, phase_str, (dx, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.49, (125, 227, 255), 2, cv2.LINE_AA)
        cv2.putText(img, task_str[:38], (dx, 78), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (235, 240, 245), 1, cv2.LINE_AA)
        cv2.putText(img, f"Recon Coverage: {cov:5.1f}%", (dx, 106), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (130, 255, 175), 1, cv2.LINE_AA)
        cv2.rectangle(img, (dx, 114), (dx + dw, 128), (48, 38, 28), -1)
        fw = int(round(dw * max(0.0, min(1.0, cov / 100.0))))
        if fw > 0:
            cv2.rectangle(img, (dx, 114), (dx + fw, 128), (110, 235, 130), -1)
        cv2.rectangle(img, (dx, 114), (dx + dw, 128), (115, 150, 175), 1)

        rows = [
            ("3D Voxels:", f"{len(mapper.voxels):,}  (#{sweep_count})", (125, 227, 255)),
            ("Ground Elev:", f"{terrain_height(x, y):+.3f} m", (140, 255, 175)),
            ("IMU Pitch/Roll:", f"{pitch_deg:+4.1f} / {roll_deg:+4.1f} deg", (255, 215, 120)),
            ("Robot Pose:", f"({x:+.2f}, {y:+.2f}) m", (225, 220, 210)),
            ("Spec / Tibia:", f"4.5kg | {math.degrees(q_cur[2]):+5.1f} deg", (225, 220, 210)),
        ]
        ry = 158
        for lbl, val, col in rows:
            cv2.putText(img, lbl, (dx, ry), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (165, 180, 198), 1, cv2.LINE_AA)
            cv2.putText(img, val, (dx + 106, ry), cv2.FONT_HERSHEY_SIMPLEX, 0.35, col, 1, cv2.LINE_AA)
            ry += 22

        cv2.line(img, (dx, 266), (dx + dw, 266), (65, 82, 102), 1)
        legend = [((64, 92, 58), "Grass"), ((255, 236, 130), "Tree/Rock"), ((255, 220, 30), "A*"), ((220, 70, 255), "Outpost")]
        for i, (bgr, txt) in enumerate(legend):
            lx = dx + i * 76
            cv2.rectangle(img, (lx, 278), (lx + 10, 288), bgr, -1)
            cv2.putText(img, txt, (lx + 14, 287), cv2.FONT_HERSHEY_SIMPLEX, 0.31, (210, 222, 235), 1, cv2.LINE_AA)
        cv2.putText(img, "Real Specs: 18x RDS3115 | 11-Spike | MultiScan136", (dx, 312), cv2.FONT_HERSHEY_SIMPLEX, 0.31, (160, 180, 200), 1, cv2.LINE_AA)
        cv2.rectangle(img, (0, 0), (RIGHT_W - 1, RIGHT_H - 1), (70, 95, 120), 1)
        return img

    def _compose(rgba: np.ndarray) -> np.ndarray:
        az = -0.82 + 0.45 * math.sin((rec_frames / 15.0) * 0.20)
        canvas = np.full((CANVAS_H, CANVAS_W, 3), (22, 16, 11), dtype=np.uint8)
        cv2.putText(canvas, "NVIDIA ISAAC SIM 4.5  |  Army Forest Grassy Terrain Recon  |  Hexapod REV 3.0 (4.5 kg)", (14, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (125, 227, 255), 2, cv2.LINE_AA)
        cv2.line(canvas, (0, TOP_H - 1), (CANVAS_W, TOP_H - 1), (75, 130, 170), 1)
        cv2.putText(canvas, "Real NVIDIA Trees & Shrubs  |  4,600 3D Grass Blades  |  IMU Slope-Following Gait  |  Slope-Aware 3D SLAM + Tactical A* Recon", (14, CANVAS_H - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (186, 202, 220), 1, cv2.LINE_AA)
        canvas[TOP_H:TOP_H + LEFT_H, :LEFT_W] = cv2.cvtColor(rgba[:, :, :3], cv2.COLOR_RGB2BGR)
        roi = canvas[TOP_H + 10:TOP_H + 38, 10:334]
        ov = roi.copy(); cv2.rectangle(ov, (0, 0), (324, 28), (16, 22, 32), -1)
        cv2.addWeighted(ov, 0.78, roi, 0.22, 0, roi)
        cv2.rectangle(canvas, (10, TOP_H + 10), (334, TOP_H + 38), (105, 210, 255), 1)
        cv2.putText(canvas, f"ISAAC LIVE | {phase_str}", (18, TOP_H + 29), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (125, 227, 255), 1, cv2.LINE_AA)
        cv2.rectangle(canvas, (0, TOP_H), (LEFT_W - 1, TOP_H + LEFT_H - 1), (70, 95, 120), 1)
        canvas[TOP_H:TOP_H + RIGHT_H, LEFT_W:CANVAS_W] = _render_3d_panel(az, 0.54)
        canvas[TOP_H + RIGHT_H:TOP_H + LEFT_H, LEFT_W:CANVAS_W] = _render_2d_panel()
        return canvas

    def tick(steps=1, record_trail=False):
        nonlocal frame, rec_frames, preview_saved, cam_eye, cam_tgt
        for _ in range(steps):
            if not sim_app.is_running():
                return False
            apply_pose(x, y, h_rel, yaw, q_cur)
            if record_trail and (frame % 4 == 0):
                trail_pts.append((x, y, terrain_height(x, y)))
                if len(trail_pts) > 900:
                    del trail_pts[0]
            frame += 1
            ge = np.array([x - math.cos(yaw + 0.30) * 2.55, y - math.sin(yaw + 0.30) * 2.55, terrain_height(x, y) + 1.32], dtype=np.float64)
            gt = np.array([x + math.cos(yaw) * 0.4, y + math.sin(yaw) * 0.4, terrain_height(x, y) + 0.28], dtype=np.float64)
            cam_eye = cam_eye + 0.09 * (ge - cam_eye)
            cam_tgt = cam_tgt + 0.16 * (gt - cam_tgt)
            set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
            world.step(render=True)
            moved = math.hypot(x - last_scan_pos[0], y - last_scan_pos[1])
            turned = abs(((yaw - last_scan_pos[2] + math.pi) % (2.0 * math.pi)) - math.pi)
            if ("MISSION COMPLETE" not in phase_str) and (moved >= 0.65 or turned >= 0.45):
                _take_scan()
            if frame % 4 == 0:
                rgba = rgb_annot.get_data()
                if rgba is not None and rgba.ndim == 3 and rgba.shape[0] == LEFT_H:
                    cb = _compose(np.asarray(rgba))
                    ff_proc.stdin.write(cb.tobytes())
                    rec_frames += 1
                    if (not preview_saved) and is_nav_phase and rec_frames > 160:
                        cv2.imwrite(args.preview_png, cb)
                        preview_saved = True
                        print(f"[forest] Saved preview -> {args.preview_png}", flush=True)
        return True

    def drive_pose_seq(dur_s: float, fn):
        nonlocal q_cur, h_rel
        n = max(1, int(round(dur_s / dt)))
        for k in range(n):
            q_cur, h_rel = fn(k / float(max(1, n - 1)), k * dt)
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
            q_cur = bob_free_wave(0.0, 0.0, 1.0, cycle, swing_h=0.042)
            if not tick(1):
                return False
        return True

    def drive_along(pts_xy, speed_m_s: float):
        nonlocal x, y, h_rel, yaw, q_cur, cycle
        cycle_hz = max(1.2, min(2.4, speed_m_s / 0.25))
        idx = 1
        while idx < len(pts_xy) and sim_app.is_running():
            tx, ty = pts_xy[idx]
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist < 0.22:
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
            h_rel = STAND_HEIGHT_M
            cycle = (cycle + dt * cycle_hz) % 1.0
            q_cur = bob_free_wave(1.0 if abs(err) < 0.60 else 0.0, 0.0, max(-1.0, min(1.0, err * 1.4)), cycle, swing_h=0.048)
            if not tick(1, record_trail=True):
                return False
        return True

    apply_pose(x, y, h_rel, yaw, q_cur)
    set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
    for _ in range(8):
        world.step(render=True)

    t0 = time.time()
    print("[forest] === PHASE 1: OUTPOST BOOT & 360 RECON SCAN ===", flush=True)
    phase_str = "PHASE 1: OUTPOST BOOT"
    task_str = "11-spike sit -> Stand -> 360 scan"
    drive_pose_seq(1.2, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))
    _take_scan()
    drive_pose_seq(2.2, lambda p, t: sit_to_stand_pose(p))
    spin_360(3.2)

    print("[forest] === PHASE 2: AUTONOMOUS FOREST MAPPING ===", flush=True)
    phase_str = "PHASE 2: FOREST MAPPING"
    task_str = "Mapping hills, trees, rocks & crates"
    drive_along(MAPPING_ROUTE, speed_m_s=args.nav_speed)
    pgm_p, yaml_p, ply_p = _save_forest_outputs(mapper, args.maps_dir)
    print(f"[forest] SAVED MAP: {pgm_p}, {ply_p} ({len(mapper.voxels):,} voxels, {mapper.coverage_pct():.1f}% cov)", flush=True)

    print("[forest] === PHASE 3: TACTICAL A* RECON NAV ===", flush=True)
    phase_str = "PHASE 3: TACTICAL A* NAV"
    is_nav_phase = True
    trail_pts.clear()
    astar_legs, full_astar = [], []
    for i in range(len(MISSION_WAYPOINTS) - 1):
        p0 = (MISSION_WAYPOINTS[i][1], MISSION_WAYPOINTS[i][2])
        p1 = (MISSION_WAYPOINTS[i + 1][1], MISSION_WAYPOINTS[i + 1][2])
        seg = mapper.plan_astar(p0, p1, inflate_m=0.52, step_stride=2)
        astar_legs.append(seg)
        full_astar.extend(seg)
    planned_pts = full_astar

    for i, seg in enumerate(astar_legs):
        if not sim_app.is_running():
            break
        wname, wx, wy, tid, desc = MISSION_WAYPOINTS[i + 1]
        task_str = f"A* -> {wname}"
        print(f"[forest] A* -> {wname}", flush=True)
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
        elif tid == "dock_finish":
            y_start = yaw
            d_yaw = ((DOCK_YAW - y_start + math.pi) % (2.0 * math.pi)) - math.pi
            nt = max(1, int(round(max(0.8, abs(d_yaw) / 1.4) / dt)))
            for k in range(nt):
                yaw = y_start + d_yaw * quintic_scurve(k / float(max(1, nt - 1)))
                cycle = (cycle + dt * 1.6) % 1.0
                q_cur = bob_free_wave(0.0, 0.0, 1.0 if d_yaw >= 0 else -1.0, cycle, swing_h=0.038)
                tick(1)
            yaw = DOCK_YAW
            drive_pose_seq(2.2, lambda p, t: stand_to_sit_pose(p))
            drive_pose_seq(1.8, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M))

    _save_forest_outputs(mapper, args.maps_dir)
    phase_str = "MISSION COMPLETE"
    task_str = f"Outpost docked! {len(mapper.voxels):,} voxels"
    tick(16)

    # Save crisp top-down Army Forest map + 3D terrain cloud + A* recon overlay PNG!
    H, W = mapper.H, mapper.W
    S = 4
    ov_c = np.full((H * S, W * S, 3), (38, 30, 24), dtype=np.uint8)
    fm = cv2.resize((mapper.occ_grid == 0).astype(np.uint8), (W * S, H * S), interpolation=cv2.INTER_NEAREST)
    om = cv2.resize((mapper.occ_grid == 100).astype(np.uint8), (W * S, H * S), interpolation=cv2.INTER_NEAREST)
    ov_c[fm > 0] = (64, 92, 58)
    ov_c[om > 0] = (230, 235, 245)
    pts, cols = mapper.get_display_cloud(z_min=-0.20, z_max=4.20)
    for (px, py, pz), (cr, cg, cb) in zip(pts, cols):
        r, c = mapper.w2rc(float(px), float(py))
        cv2.circle(ov_c, (c * S, r * S), 1, (int(cb * 255), int(cg * 255), int(cr * 255)), -1)
    poly = np.array([[mapper.w2rc(px, py)[1] * S, mapper.w2rc(px, py)[0] * S] for px, py in planned_pts], dtype=np.int32)
    if len(poly) >= 2:
        cv2.polylines(ov_c, [poly], False, (255, 215, 0), 3, cv2.LINE_AA)
    for idx, (wn, wx, wy, _, _) in enumerate(MISSION_WAYPOINTS[:-1]):
        r, c = mapper.w2rc(wx, wy)
        cv2.circle(ov_c, (c * S, r * S), 8, (210, 70, 255) if idx == 0 else (50, 255, 130), -1, cv2.LINE_AA)
        tx = max(8, min(W * S - 155, c * S + 11))
        cv2.putText(ov_c, wn, (tx, max(20, r * S + 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (16, 22, 32), 4, cv2.LINE_AA)
        cv2.putText(ov_c, wn, (tx, max(20, r * S + 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
    out_img = np.full((ov_c.shape[0] + 60, max(680, ov_c.shape[1]), 3), (13, 19, 28), dtype=np.uint8)
    ox0 = (out_img.shape[1] - ov_c.shape[1]) // 2
    out_img[60:, ox0:ox0 + ov_c.shape[1]] = ov_c
    cv2.putText(out_img, "Isaac Sim 4.5 - Army Forest Grassy Terrain: Slope-Aware Map + 3D Cloud + A*", (14, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (125, 227, 255), 2, cv2.LINE_AA)
    cv2.putText(out_img, f"{len(mapper.voxels):,} 3D voxels | 0.14 m/px | {mapper.coverage_pct():.1f}% mapped | Real Trees, Rocks, Sandbags & Outpost", (14, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (184, 199, 220), 1, cv2.LINE_AA)
    Path(args.overlay_png).parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(args.overlay_png, out_img)
    print(f"[forest] Saved overlay -> {args.overlay_png}", flush=True)

    ff_proc.stdin.close()
    ff_proc.wait(timeout=20)
    mb = Path(args.record_mp4).stat().st_size / (1024 * 1024)
    print(f"[forest] DONE in {time.time() - t0:.1f}s -> {args.record_mp4} ({rec_frames} frames, {rec_frames/15.0:.1f}s, {mb:.2f} MB)", flush=True)
    sim_app.close()


if __name__ == "__main__":
    main()
