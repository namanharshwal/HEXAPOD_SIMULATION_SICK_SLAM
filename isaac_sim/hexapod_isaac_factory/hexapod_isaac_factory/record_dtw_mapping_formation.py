#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Dedicated 3-Panel Broadcast Recorder for NVIDIA Isaac Sim 4.5 Autonomous Mapping:
  LEFT       (760x712): Live photorealistic small_warehouse_digital_twin.usd viewport
                        (realistic charging dock, zero blue octagon halo, 18-DOF gait)
  TOP-RIGHT  (680x356): Large live orbiting 3D Point Cloud Formation panel
                        (height-colored voxels + live glowing SICK multiScan136 laser rays)
  BOTTOM-RIGHT(680x356): Large live 2D Occupancy Grid Map Formation (0.06 m/px)
                        (unknown/free/occupied walls + live 2D rays + coverage bar + HUD)

Produces a dedicated showcase MP4 (+ preview PNG + 4-stage progression PNG strip)
clearly showing 0% -> 97%+ simultaneous 3D point cloud & 2D map formation during
autonomous mapping inside the real Digital Twin Warehouse.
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

from hexapod_isaac_factory.hexapod_controller import (
    BASE_FOOTPRINT_TO_BASE_LINK_Z,
    BASE_SPIKE_HEIGHT_M,
    REV3_JOINTS,
    SIT_POSE_REV3,
    STAND_HEIGHT_M,
    bob_free_wave,
    quintic_scurve,
    sit_to_stand_pose,
    stand_to_sit_pose,
)
from hexapod_isaac_factory.mapping_and_planner import LiveFactoryMapper, height_to_rgb
from hexapod_isaac_factory.run_dtw_warehouse_autonomy import (
    DOCK_XY,
    DOCK_YAW,
    DTW_WAREHOUSE_URL,
    MAPPING_ROUTE,
    _build_realistic_dock,
    _save_named,
    _yaw_to_quat_wxyz,
)

# Output layout constants (exact 1440 x 792 broadcast frame)
CANVAS_W, CANVAS_H = 1440, 792
TOP_BAR_H = 44
BOT_BAR_H = 36
LEFT_W, LEFT_H = 760, 712          # 44 + 712 + 36 = 792
RIGHT_W, RIGHT_H = 680, 356        # 760 + 680 = 1440, 356 * 2 = 712


def _make_height_colorbar(cv2_mod, w: int = 160, h: int = 10) -> np.ndarray:
    zs = np.linspace(0.18, 2.90, w, dtype=np.float32)
    cols_rgb = height_to_rgb(zs, zmin=0.18, zmax=2.90)
    bar = np.zeros((h, w, 3), dtype=np.uint8)
    bar[:, :, 0] = np.clip(cols_rgb[:, 2] * 255.0, 0, 255).astype(np.uint8)[None, :]
    bar[:, :, 1] = np.clip(cols_rgb[:, 1] * 255.0, 0, 255).astype(np.uint8)[None, :]
    bar[:, :, 2] = np.clip(cols_rgb[:, 0] * 255.0, 0, 255).astype(np.uint8)[None, :]
    return bar


def _project_points_3d(pts: np.ndarray, center: np.ndarray, az: float, el: float, cam_dist: float, f: float, pw: int, ph: int):
    """Project (N,3) world points into right-panel 2D image coords + depth z_cam."""
    ca, sa = math.cos(az), math.sin(az)
    ce, se = math.cos(el), math.sin(el)
    cam_dir = np.array([ce * ca, ce * sa, se], dtype=np.float32)
    right = np.array([-sa, ca, 0.0], dtype=np.float32)
    up = np.array([-se * ca, -se * sa, ce], dtype=np.float32)

    rel = pts.astype(np.float32) - center[None, :]
    z_cam = cam_dist - (rel @ cam_dir)
    valid = z_cam > 0.6
    sx = (pw * 0.5 + 14.0) + f * (rel @ right) / np.maximum(z_cam, 0.6)
    # Also keep syi shifted up slightly so entire amber trail stays above bottom border
    sy = (ph * 0.5 + 8.0) - f * (rel @ up) / np.maximum(z_cam, 0.6)
    return sx, sy, z_cam, valid


def _render_3d_cloud_panel(
    cv2_mod,
    colorbar: np.ndarray,
    pts_cloud: np.ndarray,
    cols_cloud: np.ndarray,
    last_hits_w: np.ndarray,
    robot_xyz: tuple[float, float, float],
    robot_yaw: float,
    trail_pts: list[tuple[float, float]],
    az: float,
    el: float,
    total_voxels: int,
    cov_pct: float,
) -> np.ndarray:
    """Crisp dark orbiting 3D point cloud formation canvas with live glowing laser rays."""
    pw, ph = RIGHT_W, RIGHT_H
    img = np.full((ph, pw, 3), (24, 17, 11), dtype=np.uint8)  # dark slate BGR (#0b1118)

    center = np.array([-2.75, -2.15, 1.00], dtype=np.float32)
    cam_dist = 11.8
    f = 555.0

    # Subtle architectural floor wireframe grid (Z = 0.0)
    gx_min, gx_max = -6.0, 0.7
    gy_min, gy_max = -6.7, 2.4
    grid_lines = []
    for gx in np.linspace(gx_min, gx_max, 8):
        grid_lines.append(((gx, gy_min, 0.0), (gx, gy_max, 0.0)))
    for gy in np.linspace(gy_min, gy_max, 10):
        grid_lines.append(((gx_min, gy, 0.0), (gx_max, gy, 0.0)))
    for p0, p1 in grid_lines:
        seg = np.array([p0, p1], dtype=np.float32)
        sx, sy, _, v = _project_points_3d(seg, center, az, el, cam_dist, f, pw, ph)
        if v.all():
            cv2_mod.line(
                img,
                (int(sx[0]), int(sy[0])),
                (int(sx[1]), int(sy[1])),
                (44, 34, 24),
                1,
                cv2_mod.LINE_AA,
            )

    # Wireframe bounding box corners at Z=0 and Z=2.9 (subtle warehouse envelope)
    z_top = 2.85
    corners = np.array([
        [gx_min, gy_min, 0.0], [gx_max, gy_min, 0.0], [gx_max, gy_max, 0.0], [gx_min, gy_max, 0.0],
        [gx_min, gy_min, z_top], [gx_max, gy_min, z_top], [gx_max, gy_max, z_top], [gx_min, gy_max, z_top],
    ], dtype=np.float32)
    csx, csy, _, cv_ok = _project_points_3d(corners, center, az, el, cam_dist, f, pw, ph)
    edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
    for i, j in edges:
        if cv_ok[i] and cv_ok[j]:
            cv2_mod.line(img, (int(csx[i]), int(csy[i])), (int(csx[j]), int(csy[j])), (64, 52, 40), 1, cv2_mod.LINE_AA)

    # Floor trail in amber
    if len(trail_pts) >= 2:
        t_arr = np.array([[tx, ty, 0.06] for tx, ty in trail_pts[::2]], dtype=np.float32)
        tsx, tsy, _, tv = _project_points_3d(t_arr, center, az, el, cam_dist, f, pw, ph)
        poly = np.array([[int(tsx[k]), int(tsy[k])] for k in range(len(t_arr)) if tv[k]], dtype=np.int32)
        if len(poly) >= 2:
            cv2_mod.polylines(img, [poly], False, (0, 195, 255), 2, cv2_mod.LINE_AA)

    # Project & depth-sort ALL accumulated 3D voxels (vectorized 2x2 splat -> super sharp!)
    if len(pts_cloud) > 0:
        sx, sy, z_cam, valid = _project_points_3d(pts_cloud, center, az, el, cam_dist, f, pw, ph)
        in_view = valid & (sx >= 1) & (sx < pw - 2) & (sy >= 34) & (sy < ph - 2)
        if np.any(in_view):
            sxi = sx[in_view].astype(np.int32)
            syi = sy[in_view].astype(np.int32)
            zci = z_cam[in_view]
            bgr = np.empty((len(sxi), 3), dtype=np.uint8)
            ci = cols_cloud[in_view]
            bgr[:, 0] = np.clip(ci[:, 2] * 255.0, 0, 255).astype(np.uint8)
            bgr[:, 1] = np.clip(ci[:, 1] * 255.0, 0, 255).astype(np.uint8)
            bgr[:, 2] = np.clip(ci[:, 0] * 255.0, 0, 255).astype(np.uint8)
            order = np.argsort(-zci)
            sxi = sxi[order]
            syi = syi[order]
            bgr = bgr[order]
            # 2x2 pixel voxel splat for vibrant dense architectural cloud
            img[syi, sxi] = bgr
            img[syi, sxi + 1] = bgr
            img[syi + 1, sxi] = bgr
            img[syi + 1, sxi + 1] = bgr

    # Live glowing SICK multiScan136 laser rays from sensor head to current scan hits!
    ox, oy, oz = robot_xyz
    origin_arr = np.array([[ox, oy, oz]], dtype=np.float32)
    osx, osy, _, ov = _project_points_3d(origin_arr, center, az, el, cam_dist, f, pw, ph)
    if last_hits_w is not None and len(last_hits_w) > 0 and ov[0]:
        sub = last_hits_w[:: max(1, len(last_hits_w) // 42)]
        hsx, hsy, _, hv = _project_points_3d(sub, center, az, el, cam_dist, f, pw, ph)
        ray_layer = img.copy()
        p_orig = (int(osx[0]), int(osy[0]))
        for k in range(len(sub)):
            if hv[k]:
                pt = (int(hsx[k]), int(hsy[k]))
                cv2_mod.line(ray_layer, p_orig, pt, (110, 255, 130), 1, cv2_mod.LINE_AA)
                cv2_mod.circle(ray_layer, pt, 2, (255, 255, 200), -1, cv2_mod.LINE_AA)
        cv2_mod.addWeighted(ray_layer, 0.34, img, 0.66, 0, img)

    # DOCK marker (magenta diamond)
    dock_arr = np.array([[DOCK_XY[0], DOCK_XY[1], 0.14]], dtype=np.float32)
    dsx, dsy, _, dv = _project_points_3d(dock_arr, center, az, el, cam_dist, f, pw, ph)
    if dv[0]:
        dp = (int(dsx[0]), int(dsy[0]))
        cv2_mod.circle(img, dp, 6, (220, 70, 255), -1, cv2_mod.LINE_AA)
        cv2_mod.circle(img, dp, 8, (255, 210, 255), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(img, "DOCK", (dp[0] + 10, dp[1] + 4), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.38, (235, 155, 255), 1, cv2_mod.LINE_AA)

    # Robot position + heading arrow (emerald)
    if ov[0]:
        p_orig = (int(osx[0]), int(osy[0]))
        head_arr = np.array([[ox + 0.65 * math.cos(robot_yaw), oy + 0.65 * math.sin(robot_yaw), oz]], dtype=np.float32)
        hdx, hdy, _, hdv = _project_points_3d(head_arr, center, az, el, cam_dist, f, pw, ph)
        if hdv[0]:
            cv2_mod.arrowedLine(img, p_orig, (int(hdx[0]), int(hdy[0])), (100, 255, 110), 2, cv2_mod.LINE_AA, tipLength=0.35)
        cv2_mod.circle(img, p_orig, 5, (80, 255, 100), -1, cv2_mod.LINE_AA)
        cv2_mod.circle(img, p_orig, 7, (255, 255, 255), 1, cv2_mod.LINE_AA)

    # Top panel header overlay
    ov_bar = img[:32, :].copy()
    cv2_mod.rectangle(img, (0, 0), (pw, 32), (26, 20, 14), -1)
    cv2_mod.addWeighted(img[:32, :], 0.85, ov_bar, 0.15, 0, img[:32, :])
    cv2_mod.line(img, (0, 32), (pw, 32), (90, 175, 220), 1)
    cv2_mod.putText(
        img,
        "LIVE 3D POINT CLOUD FORMATION  (SICK multiScan136, 0.12 m Voxels)",
        (14, 21), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.45, (125, 227, 255), 1, cv2_mod.LINE_AA,
    )
    cv2_mod.putText(
        img,
        f"{total_voxels:,} voxels",
        (pw - 125, 21), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.45, (120, 255, 170), 1, cv2_mod.LINE_AA,
    )

    # Height colorbar legend (bottom-left)
    bx, by = 14, ph - 26
    img[by:by + colorbar.shape[0], bx:bx + colorbar.shape[1]] = colorbar
    cv2_mod.rectangle(img, (bx, by), (bx + colorbar.shape[1], by + colorbar.shape[0]), (120, 140, 160), 1)
    cv2_mod.putText(img, "0.2m", (bx, by - 4), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.32, (200, 220, 235), 1, cv2_mod.LINE_AA)
    cv2_mod.putText(img, "Z height", (bx + 54, by - 4), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.32, (165, 185, 205), 1, cv2_mod.LINE_AA)
    cv2_mod.putText(img, "2.9m", (bx + 132, by - 4), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.32, (200, 220, 235), 1, cv2_mod.LINE_AA)

    cv2_mod.putText(
        img,
        f"az {math.degrees(az):+.0f} deg | Map {cov_pct:.1f}%",
        (pw - 178, ph - 12), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.36, (170, 190, 210), 1, cv2_mod.LINE_AA,
    )
    cv2_mod.rectangle(img, (0, 0), (pw - 1, ph - 1), (70, 95, 120), 1)
    return img


def _render_2d_map_panel(
    cv2_mod,
    mapper: LiveFactoryMapper,
    last_hits_w: np.ndarray,
    robot_xy: tuple[float, float],
    robot_yaw: float,
    z_base: float,
    tibia_deg: float,
    trail_pts: list[tuple[float, float]],
    phase_str: str,
    task_str: str,
    cov_pct: float,
    sweep_count: int,
) -> np.ndarray:
    """Large north-up 2D Occupancy Grid Map on left + live telemetry dashboard on right."""
    pw, ph = RIGHT_W, RIGHT_H
    img = np.full((ph, pw, 3), (24, 17, 11), dtype=np.uint8)

    # Panel header
    cv2_mod.rectangle(img, (0, 0), (pw, 32), (26, 20, 14), -1)
    cv2_mod.line(img, (0, 32), (pw, 32), (90, 175, 220), 1)
    cv2_mod.putText(
        img,
        "LIVE 2D OCCUPANCY GRID MAP  (0.06 m/px, Real-Time Ray Carving)",
        (14, 21), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.45, (125, 227, 255), 1, cv2_mod.LINE_AA,
    )
    cv2_mod.putText(
        img,
        f"{cov_pct:5.1f}% mapped",
        (pw - 122, 21), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.45, (120, 255, 170), 1, cv2_mod.LINE_AA,
    )

    # Render exact-aspect-ratio 2D occupancy grid (122x162 -> 228x304, S=2 -> 244x324 fits? Check 356-48=308)
    H, W = mapper.H, mapper.W
    scale = 1.88
    mw = int(round(W * scale))   # ~229
    mh = int(round(H * scale))   # ~305
    mx0 = 24
    my0 = 42

    mm = np.full((H, W, 3), (44, 34, 26), dtype=np.uint8)      # unknown slate
    mm[mapper.occ_grid == 0] = (96, 78, 58)                    # explored free corridor
    mm[mapper.occ_grid == 100] = (255, 236, 130)               # crisp cyan-white walls/racks
    mm_up = cv2_mod.resize(mm, (mw, mh), interpolation=cv2_mod.INTER_NEAREST)

    def w2p(wx: float, wy: float) -> tuple[int, int]:
        r, c = mapper.w2rc(wx, wy)
        return mx0 + int(round((c + 0.5) * scale)), my0 + int(round((r + 0.5) * scale))

    img[my0:my0 + mh, mx0:mx0 + mw] = mm_up

    # Thin dotted planned mapping route
    for i in range(len(MAPPING_ROUTE) - 1):
        cv2_mod.line(img, w2p(*MAPPING_ROUTE[i]), w2p(*MAPPING_ROUTE[i + 1]), (120, 145, 165), 1, cv2_mod.LINE_AA)

    # Live 2D obstacle-band laser rays from robot to current sweep hits!
    rp = w2p(*robot_xy)
    if last_hits_w is not None and len(last_hits_w) > 0:
        band = (last_hits_w[:, 2] >= 0.25) & (last_hits_w[:, 2] <= 2.20)
        obs = last_hits_w[band]
        if len(obs) > 0:
            sub = obs[:: max(1, len(obs) // 36)]
            rl = img[my0:my0 + mh, mx0:mx0 + mw].copy()
            rpl = (rp[0] - mx0, rp[1] - my0)
            for hx, hy, _ in sub:
                hp = w2p(float(hx), float(hy))
                hpl = (max(0, min(mw - 1, hp[0] - mx0)), max(0, min(mh - 1, hp[1] - my0)))
                cv2_mod.line(rl, rpl, hpl, (110, 255, 135), 1, cv2_mod.LINE_AA)
            cv2_mod.addWeighted(rl, 0.36, img[my0:my0 + mh, mx0:mx0 + mw], 0.64, 0, img[my0:my0 + mh, mx0:mx0 + mw])

    # Executed amber trail
    if len(trail_pts) >= 2:
        poly = np.array([w2p(tx, ty) for tx, ty in trail_pts[::2]], dtype=np.int32)
        cv2_mod.polylines(img, [poly], False, (0, 195, 255), 2, cv2_mod.LINE_AA)

    # DOCK pad marker (magenta)
    dp = w2p(*DOCK_XY)
    cv2_mod.rectangle(img, (dp[0] - 6, dp[1] - 6), (dp[0] + 6, dp[1] + 6), (220, 70, 255), -1)
    cv2_mod.rectangle(img, (dp[0] - 6, dp[1] - 6), (dp[0] + 6, dp[1] + 6), (255, 220, 255), 1)
    cv2_mod.putText(img, "DOCK", (dp[0] + 9, dp[1] + 4), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.34, (240, 165, 255), 1, cv2_mod.LINE_AA)

    # Robot emerald heading arrow
    hx = robot_xy[0] + 0.65 * math.cos(robot_yaw)
    hy = robot_xy[1] + 0.65 * math.sin(robot_yaw)
    cv2_mod.arrowedLine(img, rp, w2p(hx, hy), (100, 255, 110), 2, cv2_mod.LINE_AA, tipLength=0.4)
    cv2_mod.circle(img, rp, 5, (80, 255, 100), -1, cv2_mod.LINE_AA)
    cv2_mod.circle(img, rp, 6, (255, 255, 255), 1, cv2_mod.LINE_AA)

    cv2_mod.rectangle(img, (mx0, my0), (mx0 + mw, my0 + mh), (100, 130, 155), 1)
    # 1.0 m scale bar at bottom-left of map
    sb_px = int(round((1.0 / mapper.res) * scale))
    cv2_mod.line(img, (mx0 + 8, my0 + mh - 10), (mx0 + 8 + sb_px, my0 + mh - 10), (240, 240, 240), 2)
    cv2_mod.putText(img, "1.0 m", (mx0 + 8, my0 + mh - 14), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.30, (240, 240, 240), 1, cv2_mod.LINE_AA)
    cv2_mod.putText(img, "N (+Y)", (mx0 + mw - 42, my0 + 14), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.31, (190, 210, 225), 1, cv2_mod.LINE_AA)

    # Right-side clean telemetry & legend dashboard (x = 282 .. 662)
    dx = 282
    dw = pw - dx - 18
    cv2_mod.putText(img, phase_str, (dx, 62), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.56, (125, 227, 255), 2, cv2_mod.LINE_AA)
    cv2_mod.putText(img, task_str[:42], (dx, 84), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.38, (235, 240, 245), 1, cv2_mod.LINE_AA)

    # Progress bar: Autonomous Map Coverage
    cv2_mod.putText(img, f"Map Coverage: {cov_pct:5.1f}%", (dx, 114), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.44, (130, 255, 175), 1, cv2_mod.LINE_AA)
    bx0, by0, bh = dx, 122, 16
    cv2_mod.rectangle(img, (bx0, by0), (bx0 + dw, by0 + bh), (48, 38, 28), -1)
    fill_w = int(round(dw * max(0.0, min(1.0, cov_pct / 100.0))))
    if fill_w > 0:
        cv2_mod.rectangle(img, (bx0, by0), (bx0 + fill_w, by0 + bh), (110, 235, 130), -1)
    cv2_mod.rectangle(img, (bx0, by0), (bx0 + dw, by0 + bh), (115, 150, 175), 1)

    # Live numeric telemetry rows
    rows = [
        ("3D Voxels Built:", f"{len(mapper.voxels):,}", (125, 227, 255)),
        ("Live Scan Rays:", f"{len(last_hits_w) if last_hits_w is not None else 0:,} pts  (#{sweep_count})", (140, 255, 175)),
        ("Robot Pose:", f"({robot_xy[0]:+.2f}, {robot_xy[1]:+.2f}) m  Yaw {math.degrees(robot_yaw)%360:3.0f} deg", (225, 220, 210)),
        ("Body / Tibia:", f"Z = {z_base*1000:5.1f} mm  |  Tibia {tibia_deg:+5.1f} deg", (225, 220, 210)),
        ("Saved Outputs:", "small_warehouse_map.{pgm,yaml} + .ply", (185, 200, 220)),
    ]
    ry = 166
    for lbl, val, col in rows:
        cv2_mod.putText(img, lbl, (dx, ry), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.37, (165, 180, 198), 1, cv2_mod.LINE_AA)
        cv2_mod.putText(img, val, (dx + 122, ry), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.37, col, 1, cv2_mod.LINE_AA)
        ry += 23

    # Compact legend box at bottom-right
    ly0 = 282
    cv2_mod.line(img, (dx, ly0 - 12), (dx + dw, ly0 - 12), (65, 82, 102), 1)
    legend = [
        ((255, 236, 130), "Wall / Rack"),
        ((96, 78, 58), "Free Aisle"),
        ((110, 255, 135), "Live Ray"),
        ((0, 195, 255), "Robot Trail"),
        ((220, 70, 255), "Dock Pad"),
        ((80, 255, 100), "Hexapod"),
    ]
    for idx, (bgr, text) in enumerate(legend):
        col_i = idx % 3
        row_i = idx // 3
        lx = dx + col_i * 124
        ly = ly0 + row_i * 22
        cv2_mod.rectangle(img, (lx, ly), (lx + 11, ly + 11), bgr, -1)
        cv2_mod.rectangle(img, (lx, ly), (lx + 11, ly + 11), (180, 195, 210), 1)
        cv2_mod.putText(img, text, (lx + 17, ly + 10), cv2_mod.FONT_HERSHEY_SIMPLEX, 0.35, (210, 222, 235), 1, cv2_mod.LINE_AA)

    cv2_mod.rectangle(img, (0, 0), (pw - 1, ph - 1), (70, 95, 120), 1)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hexapod-usd", default=str(DEFAULT_HEXAPOD_USD))
    ap.add_argument("--warehouse-url", default=DTW_WAREHOUSE_URL)
    ap.add_argument("--maps-dir", default=str(DEFAULT_MAPS_DIR))
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--nav-speed", type=float, default=0.50)
    ap.add_argument("--record-mp4", default=str(REPO_ROOT / "videos" / "07_isaacsim_pointcloud_map_formation.mp4"))
    ap.add_argument("--preview-png", default=str(REPO_ROOT / "videos" / "preview_v7_pointcloud_map.png"))
    ap.add_argument("--progression-png", default=str(REPO_ROOT / "assets" / "dtw_pointcloud_map_progression.png"))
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
    from pxr import Gf, Sdf, UsdGeom, UsdLux
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation as Articulation
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.viewports import set_camera_view

    if not Path(args.hexapod_usd).exists():
        print(f"[maprec] ERROR: {args.hexapod_usd} not found.", flush=True)
        sim_app.close()
        return

    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 30.0)
    stage = omni.usd.get_context().get_stage()
    print(f"[maprec] Loading REAL Digital Twin Warehouse: {args.warehouse_url}", flush=True)
    add_reference_to_stage(usd_path=args.warehouse_url, prim_path="/World/Warehouse")
    for _ in range(15):
        sim_app.update()

    # Subtle industrial overhead bay lights matching photorealistic warehouse look
    for i, (lx, ly) in enumerate([(-3.2, -4.2), (-3.2, 0.2), (-0.4, -2.0), (-0.8, 1.5)]):
        rl = UsdLux.RectLight.Define(stage, Sdf.Path(f"/World/WarehouseFill_{i}"))
        rl.CreateWidthAttr(2.4); rl.CreateHeightAttr(1.4); rl.CreateIntensityAttr(2900.0)
        rl.CreateColorAttr(Gf.Vec3f(0.98, 0.99, 1.0))
        UsdGeom.Xformable(rl).AddTranslateOp().Set(Gf.Vec3d(lx, ly, 3.85))

    _build_realistic_dock(stage, DOCK_XY, yaw=DOCK_YAW)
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

    # Crisp 2.6 cm height-colored 3D point cloud dots visible live inside Isaac Sim viewport!
    pc_prim = UsdGeom.Points.Define(stage, Sdf.Path("/World/LivePointCloud3D"))
    pc_prim.CreateWidthsAttr([0.026])
    pc_prim.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    pc_color_pv = pc_prim.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)

    physx_query = omni.physx.get_physx_scene_query_interface()
    ms_elev = np.deg2rad(np.linspace(-22.5, 42.5, 16, dtype=np.float32))
    ms_azim = np.linspace(-math.pi, math.pi, 96, endpoint=False, dtype=np.float32)

    world.reset()
    for _ in range(6):
        world.step(render=True)

    Path(args.record_mp4).parent.mkdir(parents=True, exist_ok=True)
    cam_rp = rep.create.render_product("/OmniverseKit_Persp", [LEFT_W, LEFT_H], name="MapRecRP")
    rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb_annot.attach([cam_rp])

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

    cam_prim = stage.GetPrimAtPath("/OmniverseKit_Persp")
    if cam_prim.IsValid():
        UsdGeom.Camera(cam_prim).CreateFocalLengthAttr(16.5)

    dof_names = list(robot.dof_names or [])
    dof_idx = {n: i for i, n in enumerate(dof_names)}
    has_base_fp = any(p.GetName() == "base_footprint" for p in stage.Traverse() if str(p.GetPath()).startswith("/World/Hexapod"))
    fp_offset = BASE_FOOTPRINT_TO_BASE_LINK_Z if has_base_fp else 0.0

    mapper = LiveFactoryMapper(xmin=-6.4, xmax=0.9, ymin=-7.0, ymax=2.7, res_2d=0.06, voxel_3d=0.12, max_display_pts=12000)
    colorbar = _make_height_colorbar(cv2)

    x, y, z_base, yaw = DOCK_XY[0], DOCK_XY[1], BASE_SPIKE_HEIGHT_M, DOCK_YAW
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
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Seated flush at Dock (0% map -> scanning...)"
    orbit_override_az: float | None = None
    orbit_override_el: float | None = None
    preview_saved = False
    stage_snaps: dict[str, np.ndarray] = {}
    stage_targets = [("35%", 35.0), ("60%", 60.0), ("82%", 82.0)]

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
        if ry < -4.2:
            ex = -5.2 if rx > -2.5 else rx + 1.85
            ey, ez = -5.95, 1.38
        elif rx > -1.3:
            ex = -0.25
            ey = max(-6.1, min(1.85, ry - 2.35 if ry > -2.0 else ry + 2.35))
            ez = 1.38
        elif ry > 0.7:
            ex = -4.9 if rx > -2.5 else rx + 2.1
            ey, ez = 1.55, 1.40
        else:
            ex = -2.85
            ey = max(-5.8, min(1.8, ry - 2.35 if ry > -2.0 else ry + 2.35))
            ez = 1.38
        return np.array([ex, ey, ez], dtype=np.float64), np.array([rx, ry, 0.24], dtype=np.float64)

    def _take_clean_scan():
        nonlocal last_scan_pos, last_hits_w, cached_pts, cached_cols, sweep_count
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
            last_hits_w = pts_w
            sweep_count += 1
            mapper.integrate_scan(pts_w, (ox, oy))
        last_scan_pos = (x, y, yaw)
        if mapper.dirty:
            pts, cols = mapper.get_display_cloud(z_min=0.18, z_max=2.90)
            cached_pts, cached_cols = pts, cols
            if len(pts) > 0:
                pc_prim.CreatePointsAttr([Gf.Vec3f(float(p[0]), float(p[1]), float(p[2])) for p in pts])
                pc_color_pv.Set([Gf.Vec3f(float(c[0]), float(c[1]), float(c[2])) for c in cols])
            mapper.dirty = False

    def _compose_3panel(rgba: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        t_vid = rec_frames / 15.0
        cov = mapper.coverage_pct()
        az = orbit_override_az if orbit_override_az is not None else (-0.82 + 0.42 * math.sin(t_vid * 0.24))
        el = orbit_override_el if orbit_override_el is not None else 0.56
        oz = float(z_base + 0.188755)

        canvas = np.full((CANVAS_H, CANVAS_W, 3), (22, 16, 11), dtype=np.uint8)

        # Top & bottom broadcast bars
        cv2.putText(
            canvas,
            "NVIDIA ISAAC SIM 4.5  |  Autonomous Mapping: Live 3D Point Cloud + 2D Map Formation  |  Digital Twin Warehouse",
            (18, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (125, 227, 255), 2, cv2.LINE_AA,
        )
        cv2.line(canvas, (0, TOP_BAR_H - 1), (CANVAS_W, TOP_BAR_H - 1), (75, 130, 170), 1)
        cv2.putText(
            canvas,
            "small_warehouse_digital_twin.usd  |  16-ch SICK multiScan136 PhysX Ray-Cast  |  0.06 m/px 2D Grid + 0.12 m 3D Voxels  |  Realistic Stride-Matched 18-DOF Hexapod",
            (18, CANVAS_H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (186, 202, 220), 1, cv2.LINE_AA,
        )

        # LEFT: Live unobstructed Isaac Sim viewport
        left_bgr = cv2.cvtColor(rgba[:, :, :3], cv2.COLOR_RGB2BGR)
        canvas[TOP_BAR_H:TOP_BAR_H + LEFT_H, :LEFT_W] = left_bgr
        # Minimal corner phase pill (keeps warehouse & hexapod 100% unobstructed!)
        pill_w = 378
        roi = canvas[TOP_BAR_H + 12:TOP_BAR_H + 46, 12:12 + pill_w]
        ov = roi.copy()
        cv2.rectangle(ov, (0, 0), (pill_w, 34), (16, 22, 32), -1)
        cv2.addWeighted(ov, 0.78, roi, 0.22, 0, roi)
        cv2.rectangle(canvas, (12, TOP_BAR_H + 12), (12 + pill_w, TOP_BAR_H + 46), (105, 210, 255), 1)
        cv2.putText(
            canvas,
            f"ISAAC SIM LIVE  |  {phase_str}",
            (22, TOP_BAR_H + 34), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (125, 227, 255), 1, cv2.LINE_AA,
        )
        cv2.rectangle(canvas, (0, TOP_BAR_H), (LEFT_W - 1, TOP_BAR_H + LEFT_H - 1), (70, 95, 120), 1)

        # TOP-RIGHT: Large orbiting 3D point cloud formation
        p3d = _render_3d_cloud_panel(
            cv2, colorbar, cached_pts, cached_cols, last_hits_w,
            (x, y, oz), yaw, trail_pts, az, el, len(mapper.voxels), cov,
        )
        canvas[TOP_BAR_H:TOP_BAR_H + RIGHT_H, LEFT_W:CANVAS_W] = p3d

        # BOTTOM-RIGHT: Large 2D Occupancy Grid + live telemetry dashboard
        p2d = _render_2d_map_panel(
            cv2, mapper, last_hits_w, (x, y), yaw, z_base,
            math.degrees(q_cur[2]), trail_pts, phase_str, task_str, cov, sweep_count,
        )
        canvas[TOP_BAR_H + RIGHT_H:TOP_BAR_H + LEFT_H, LEFT_W:CANVAS_W] = p2d
        return canvas, p3d, p2d

    def _capture_stage_card(label: str, p3d: np.ndarray, p2d: np.ndarray, cov: float) -> np.ndarray:
        """Stack 3D cloud above 2D map into a crisp vertical column card for the 4-stage strip."""
        card = np.vstack([p3d, p2d])
        card = cv2.resize(card, (420, 440), interpolation=cv2.INTER_AREA)
        out = np.full((476, 420, 3), (22, 16, 11), dtype=np.uint8)
        out[36:, :] = card
        cv2.putText(out, f"{label}  |  {cov:.1f}% Map  |  {len(mapper.voxels):,} Voxels", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (125, 227, 255), 1, cv2.LINE_AA)
        cv2.rectangle(out, (0, 0), (419, 475), (85, 115, 145), 1)
        return out

    def tick(steps=1, record_trail=False, scan_enabled=True, scan_move_thresh=0.45, scan_yaw_thresh=0.32):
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
            ge, gt = _compute_clear_camera(x, y)
            cam_eye = cam_eye + 0.08 * (ge - cam_eye)
            cam_tgt = cam_tgt + 0.14 * (gt - cam_tgt)
            set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
            world.step(render=True)
            if scan_enabled:
                moved = math.hypot(x - last_scan_pos[0], y - last_scan_pos[1])
                turned = abs(((yaw - last_scan_pos[2] + math.pi) % (2.0 * math.pi)) - math.pi)
                if moved >= scan_move_thresh or turned >= scan_yaw_thresh:
                    _take_clean_scan()
            if frame % 3 == 0:
                rgba = rgb_annot.get_data()
                if rgba is not None and rgba.ndim == 3 and rgba.shape[0] == LEFT_H:
                    canvas, p3d, p2d = _compose_3panel(np.asarray(rgba))
                    ff_proc.stdin.write(canvas.tobytes())
                    rec_frames += 1
                    cov = mapper.coverage_pct()
                    for lbl, thresh in stage_targets:
                        if lbl not in stage_snaps and cov >= thresh:
                            stage_snaps[lbl] = _capture_stage_card(f"Stage ({lbl})", p3d, p2d, cov)
                    if (not preview_saved) and cov >= 62.0:
                        cv2.imwrite(args.preview_png, canvas)
                        preview_saved = True
                        print(f"[maprec] Saved mid-mapping preview -> {args.preview_png} (cov={cov:.1f}%, voxels={len(mapper.voxels):,})", flush=True)
        return True

    def drive_pose_seq(dur_s: float, fn, scan_enabled=True):
        nonlocal q_cur, z_base
        n = max(1, int(round(dur_s / dt)))
        for k in range(n):
            q_cur, z_base = fn(k / float(max(1, n - 1)), k * dt)
            if not tick(1, scan_enabled=scan_enabled):
                return False
        return True

    def spin_360(dur_s: float = 3.8):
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

    def drive_along(pts_xy, speed_m_s: float):
        nonlocal x, y, z_base, yaw, q_cur, cycle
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
            max_dy = 1.65 * dt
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

    # Warm up initial camera right at the charging dock (empty map!)
    apply_robot_state(x, y, z_base, yaw, q_cur)
    set_camera_view(eye=cam_eye, target=cam_tgt, camera_prim_path="/OmniverseKit_Persp")
    for _ in range(8):
        world.step(render=True)

    t0 = time.time()
    print("[maprec] === PHASE 1: DOCK BOOT (0% MAP) -> STAND -> 360° INIT SWEEP ===", flush=True)
    phase_str = "PHASE 1: DOCK BOOT"
    task_str = "Seated flush at Charging Dock (0% mapped)"
    # Show clean empty 0% state for ~0.9s before first sweep bursts out!
    drive_pose_seq(1.0, lambda p, t: (SIT_POSE_REV3.copy(), BASE_SPIKE_HEIGHT_M), scan_enabled=False)

    task_str = "Standing (0 deg tibia) + First 16-ch Sweep!"
    _take_clean_scan()
    drive_pose_seq(2.4, lambda p, t: sit_to_stand_pose(p), scan_enabled=True)

    phase_str = "PHASE 1: 360 DEG INIT SCAN"
    task_str = "Sweeping staging bay around the dock"
    spin_360(3.6)

    print("[maprec] === PHASE 2: AUTONOMOUS MAPPING LOOP ===", flush=True)
    phase_str = "PHASE 2: AUTO MAPPING"
    task_str = "Mapping racks, bins, crates & cage"
    drive_along(MAPPING_ROUTE, speed_m_s=args.nav_speed)

    pgm_p, yaml_p, ply_p = _save_named(mapper, args.maps_dir)
    print(f"[maprec] SAVED: {pgm_p}, {ply_p} ({len(mapper.voxels):,} voxels, {mapper.coverage_pct():.1f}% cov)", flush=True)

    # Smoothly face dock heading and sit flush while orbiting the finished 3D cloud!
    phase_str = "MAP SAVED & DOCKED"
    task_str = f"Saved {len(mapper.voxels):,} voxels ({mapper.coverage_pct():.1f}% cov)"
    y_start = yaw
    d_yaw = ((DOCK_YAW - y_start + math.pi) % (2.0 * math.pi)) - math.pi
    n_turn = max(1, int(round(max(0.8, abs(d_yaw) / 1.4) / dt)))
    for k in range(n_turn):
        yaw = y_start + d_yaw * quintic_scurve(k / float(max(1, n_turn - 1)))
        cycle = (cycle + dt * 1.6) % 1.0
        q_cur = bob_free_wave(0.0, 0.0, 1.0 if d_yaw >= 0 else -1.0, cycle, swing_h=0.036)
        tick(1, scan_enabled=False)
    yaw = DOCK_YAW
    drive_pose_seq(2.2, lambda p, t: stand_to_sit_pose(p), scan_enabled=False)

    # Final 4.2s hero orbit showcase around the finished 3D point cloud!
    orbit_steps = int(round(4.2 / dt))
    az_base = -0.82
    for k in range(orbit_steps):
        p = k / float(max(1, orbit_steps - 1))
        orbit_override_az = az_base + 1.35 * quintic_scurve(p)
        orbit_override_el = 0.56 + 0.14 * math.sin(p * math.pi)
        q_cur = SIT_POSE_REV3.copy()
        z_base = BASE_SPIKE_HEIGHT_M
        tick(1, scan_enabled=False)

    # Save 4-stage progression strip PNG (35%, 60%, 82%, Final!)
    rgba_fin = rgb_annot.get_data()
    if rgba_fin is not None and rgba_fin.ndim == 3 and rgba_fin.shape[0] == LEFT_H:
        orbit_override_az = -0.62
        orbit_override_el = 0.58
        _, p3d_fin, p2d_fin = _compose_3panel(np.asarray(rgba_fin))
        stage_snaps["Final"] = _capture_stage_card("Final (Docked)", p3d_fin, p2d_fin, mapper.coverage_pct())
        if not preview_saved:
            canvas_fin, _, _ = _compose_3panel(np.asarray(rgba_fin))
            cv2.imwrite(args.preview_png, canvas_fin)

    ordered = [stage_snaps[k] for k in ("35%", "60%", "82%", "Final") if k in stage_snaps]
    if len(ordered) >= 2:
        row = np.hstack(ordered)
        hdr = np.full((58, row.shape[1], 3), (22, 16, 11), dtype=np.uint8)
        cv2.putText(
            hdr,
            "Isaac Sim 4.5 Digital Twin Warehouse - Autonomous 3D Point Cloud + 2D Map Formation Progression",
            (18, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (125, 227, 255), 2, cv2.LINE_AA,
        )
        cv2.putText(
            hdr,
            f"16-ch SICK multiScan136 PhysX Ray-Cast  |  Final: {len(mapper.voxels):,} height-colored 3D voxels  |  {mapper.coverage_pct():.1f}% mapped  |  Zero self-hit",
            (18, 47), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (186, 202, 220), 1, cv2.LINE_AA,
        )
        strip = np.vstack([hdr, row])
        Path(args.progression_png).parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(args.progression_png, strip)
        print(f"[maprec] Saved progression strip -> {args.progression_png} ({len(ordered)} stages)", flush=True)

    ff_proc.stdin.close()
    ff_proc.wait(timeout=20)
    mb = Path(args.record_mp4).stat().st_size / (1024 * 1024)
    print(f"[maprec] DONE in {time.time() - t0:.1f}s -> {args.record_mp4} ({rec_frames} frames, {rec_frames/15.0:.1f}s, {mb:.2f} MB)", flush=True)
    sim_app.close()


if __name__ == "__main__":
    main()
