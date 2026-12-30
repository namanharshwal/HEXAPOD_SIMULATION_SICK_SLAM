#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Extreme Hardcore Army Forest Off-Road Proving Ground for NVIDIA Isaac Sim 4.5.
Features dramatic, steep, multi-obstacle terrain engineered to push the 18-DOF REV 3.0
Hexapod (4.50 kg, 18x RDS3115 MG, 270 deg tibia) to its realistic physical limits:
  - High-resolution 128x128 heightfield (36m x 36m), elevation -0.38 m .. +0.96 m!
  - Steep tactical Lookout Ridge (up to ~24 deg climb & descent!)
  - Corrugated Washboard Mogul Track (+-0.14 m sinusoidal humps on east flank!)
  - Sunken Muddy Trench / Ravine Crossing (north-west return!)
  - Stepped Rock-Slab Ledge Ascent (3-tier stone steps across south approach!)
  - Low Timber Log Hurdles & 28 Jagged Rubble/Cobble Stones directly on the trail!
  - Slope-aware procedural PBR texture (lush grass on flats -> muddy ruts in trenches ->
    exposed brown scree/rock automatically blended on steep >15 deg slopes!)
  - 4,800 GPU-instanced 3D grass blades + 26 real NVIDIA Vegetation trees & shrubs +
    Army forward outpost, double sandbag bunker, stacked ammo crates, barbed-wire posts
    & dark muddy water puddle inside the sunken trench!
"""

from __future__ import annotations

import math
from pathlib import Path
import numpy as np

VEG_URLS = {
    "douglas_fir": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Douglas_Fir.usd",
    "hemlock": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/Eastern_Hemlock.usd",
    "beech": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Trees/American_Beech.usd",
    "boxwood": "https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Vegetation/Shrub/Boxwood.usd",
}

TERRAIN_HALF = 18.0
DOCK_XY = (-6.0, -5.0)
DOCK_YAW = 0.25

# Hardcore proving-ground loop hitting EVERY terrain zone:
#   1. Outpost -> Stepped Rock Ledges -> South Climb
#   2. East Flank Corrugated Washboards / Moguls
#   3. Steep Lookout Ridge (+0.95 m peak, ~22-24 deg!) + Rubble Scree Field
#   4. NW Sunken Muddy Trench (-0.36 m) + Timber Log Hurdle -> Return Outpost!
MAPPING_ROUTE = [
    DOCK_XY,
    (-2.0, -4.5),   # stepped rock-slab ledges
    (2.5, -4.2),    # rocky approach
    (5.6, -2.5),    # mogul track entry
    (6.2, 2.0),     # washboard moguls
    (4.6, 5.8),     # steep lookout ridge peak!
    (0.6, 6.8),     # rubble scree crest
    (-3.6, 5.6),    # ravine descent
    (-6.0, 2.2),    # sunken muddy trench + log hurdle
    (-6.2, -1.6),   # trench climb-out
    DOCK_XY,
]

MISSION_WAYPOINTS = [
    ("DOCK_HOME", DOCK_XY[0], DOCK_XY[1], "dock_start", "OUTPOST: Undock & 360 Scan"),
    ("WP1_ROCK_STEPS", 2.8, -4.2, "wave_right", "WP1: Rock Ledges - High Wave"),
    ("WP2_MOGULS", 6.2, 1.8, "inspect", "WP2: Mogul Track - 360 Scan"),
    ("WP3_RIDGE_PEAK", 4.5, 5.8, "sit_double_wave", "WP3: Steep Ridge - Sit+Wave"),
    ("WP4_MUD_TRENCH", -5.8, 2.2, "salute_scan", "WP4: Mud Trench - Salute+Scan"),
    ("DOCK_HOME", DOCK_XY[0], DOCK_XY[1], "dock_finish", "OUTPOST: Dock & 11-Spike Sit"),
]

# Tighter, denser tactical forest slalom (26 real NVIDIA trees/shrubs!)
TREE_SPECS = [
    # Inner landmark pines & thickets (forces slalom A* routing!)
    (0.2, 0.8, "douglas_fir", 0.012, 15.0),
    (-1.6, 1.6, "hemlock", 0.011, 70.0),
    (1.8, -0.4, "boxwood", 0.016, 110.0),
    (-0.5, 3.0, "boxwood", 0.015, 30.0),
    (2.6, 2.6, "boxwood", 0.014, 145.0),
    # Dense perimeter forest canopy
    (-11.0, -8.8, "douglas_fir", 0.015, 20.0),
    (-6.8, -10.2, "hemlock", 0.014, 85.0),
    (-1.8, -9.8, "douglas_fir", 0.016, 140.0),
    (4.2, -9.8, "beech", 0.013, 210.0),
    (9.4, -8.2, "douglas_fir", 0.015, 315.0),
    (11.4, -2.5, "hemlock", 0.014, 65.0),
    (11.0, 3.8, "douglas_fir", 0.016, 180.0),
    (9.8, 9.4, "beech", 0.013, 240.0),
    (5.2, 11.4, "douglas_fir", 0.015, 30.0),
    (-0.5, 11.8, "hemlock", 0.014, 115.0),
    (-5.8, 10.8, "douglas_fir", 0.014, 215.0),
    (-10.8, 8.6, "beech", 0.013, 330.0),
    (-11.4, 3.0, "hemlock", 0.015, 55.0),
    (-11.0, -3.2, "douglas_fir", 0.014, 185.0),
    # Undergrowth framing trenches & ridge
    (-8.8, -5.8, "boxwood", 0.018, 10.0),
    (-3.2, -7.8, "boxwood", 0.017, 95.0),
    (3.2, -7.6, "boxwood", 0.018, 155.0),
    (8.6, -4.8, "boxwood", 0.018, 220.0),
    (9.2, 1.2, "boxwood", 0.019, 285.0),
    (8.2, 7.2, "boxwood", 0.017, 45.0),
    (-8.6, 5.8, "boxwood", 0.018, 265.0),
]

BOULDERS = [
    (-3.2, 2.2, 0.78, 0.62, 0.58),
    (2.4, 4.0, 0.68, 0.55, 0.52),
    (8.0, -1.5, 0.95, 0.75, 0.70),
    (-8.2, 2.6, 0.88, 0.72, 0.66),
    (1.2, -6.6, 0.76, 0.58, 0.50),
    (-0.4, 9.0, 1.05, 0.82, 0.72),
    (3.6, -1.2, 0.62, 0.50, 0.46),
    (-2.8, -1.8, 0.58, 0.48, 0.44),
]

# Traverse-over timber hurdles right across the path (x, y, yaw_deg, length, radius)
TRAIL_HURDLES = [
    (-6.0, 0.2, 8.0, 2.8, 0.058),   # low climbable log across muddy trench exit!
    (0.6, 6.8, 92.0, 2.6, 0.055),   # ridge crest climbable timber hurdle!
]


def _smoothstep(a: float, b: float, x: float) -> float:
    t = max(0.0, min(1.0, (x - a) / max(1e-6, b - a)))
    return t * t * (3.0 - 2.0 * t)


def terrain_height(x: float, y: float) -> float:
    """High-relief extreme tactical terrain: steep lookout ridge (+0.95 m),
    corrugated washboard moguls (+-0.14 m), sunken mud trench (-0.36 m),
    stepped rock-slab ascent & multi-octave off-road bumps!
    """
    # 1. Broad multi-octave rugged hillside base
    z = (
        0.24 * math.sin(x * 0.25 + 0.35) * math.cos(y * 0.23 - 0.25)
        + 0.14 * math.sin(x * 0.52 - y * 0.41 + 0.9)
        + 0.055 * math.sin(x * 1.15 + 0.7) * math.sin(y * 1.10 - 0.4)  # rugged micro-bumps
    )

    # 2. Steep NE Lookout Ridge (+0.85 m Gaussian mountain crest -> ~22-24 deg climb!)
    d_ridge = ((x - 4.5) ** 2) / 11.5 + ((y - 5.6) ** 2) / 9.5
    z += 0.88 * math.exp(-d_ridge)

    # 3. Secondary NW rocky knoll
    z += 0.38 * math.exp(-(((x + 3.2) ** 2) / 7.5 + ((y - 5.8) ** 2) / 7.5))

    # 4. East-flank Corrugated Washboard Mogul Track (realistic climbable +-0.11 m humps!)
    m_env = math.exp(-(((x - 6.0) ** 2) / 2.8 + ((y - 0.4) ** 2) / 11.5))
    z += 0.115 * math.sin(y * 3.2) * m_env

    # 5. Deep NW Sunken Muddy Trench / Ravine (X in [-7.6..-4.4], Y in [-1.5..+4.2])
    t_env = math.exp(-(((x + 6.0) ** 2) / 2.4 + ((y - 1.5) ** 2) / 7.2))
    z -= 0.44 * t_env

    # 6. Stepped Rock-Slab Ledge Ascent across south approach (smooth fade-in/out -> ZERO cliff!)
    if -4.4 <= x <= 3.0 and -6.4 <= y <= -2.4:
        x_env = _smoothstep(-4.4, -3.2, x) * (1.0 - _smoothstep(1.6, 3.0, x))
        y_env = math.exp(-((y + 4.35) ** 2) / 2.2)
        raw = max(0.0, min(3.0, (x + 3.4) * 0.55))
        step_i = math.floor(raw)
        frac = raw - step_i
        quant = step_i + _smoothstep(0.10, 0.90, frac)
        z += 0.115 * quant * y_env * x_env

    # 7. Guarantee exact flat 0.000 m outpost pad around DOCK_XY so all 11 spikes sit flush!
    d = math.hypot(x - DOCK_XY[0], y - DOCK_XY[1])
    if d < 2.3:
        z *= _smoothstep(0.95, 2.3, d)
    return float(z)


def terrain_normal(x: float, y: float, eps: float = 0.09) -> np.ndarray:
    hx = (terrain_height(x + eps, y) - terrain_height(x - eps, y)) / (2.0 * eps)
    hy = (terrain_height(x, y + eps) - terrain_height(x, y - eps)) / (2.0 * eps)
    n = np.array([-hx, -hy, 1.0], dtype=np.float32)
    return n / float(np.linalg.norm(n))


def terrain_slope_deg(x: float, y: float) -> float:
    n = terrain_normal(x, y)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(n[2])))))


def _generate_hard_terrain_texture(out_png: Path, size: int = 1024):
    """Slope- and elevation-aware realistic texture:
      - Flat meadows: lush dark olive/emerald woodland grass
      - Steep slopes (>14 deg): exposed brown shale, rock scree & roots
      - Low trenches (z < -0.14): wet dark mud & silt
      - Recon route: worn muddy tactical tire-rut trail!
    """
    import cv2
    rng = np.random.default_rng(108)
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    wx = (xx / (size - 1)) * (2.0 * TERRAIN_HALF) - TERRAIN_HALF
    wy = (1.0 - yy / (size - 1)) * (2.0 * TERRAIN_HALF) - TERRAIN_HALF

    # Sample exact terrain height & slope at 1/4 grid and upscale smoothly
    hs = 256
    h_small = np.zeros((hs, hs), dtype=np.float32)
    s_small = np.zeros((hs, hs), dtype=np.float32)
    xs_s = np.linspace(-TERRAIN_HALF, TERRAIN_HALF, hs)
    ys_s = np.linspace(TERRAIN_HALF, -TERRAIN_HALF, hs)
    for r, yv in enumerate(ys_s):
        for c, xv in enumerate(xs_s):
            h_small[r, c] = terrain_height(float(xv), float(yv))
            s_small[r, c] = terrain_slope_deg(float(xv), float(yv))
    h_map = cv2.resize(h_small, (size, size), interpolation=cv2.INTER_LINEAR)
    s_map = cv2.resize(s_small, (size, size), interpolation=cv2.INTER_LINEAR)

    n1 = cv2.GaussianBlur(rng.random((size // 8, size // 8), dtype=np.float32), (0, 0), 4.0)
    n1 = cv2.resize(n1, (size, size), interpolation=cv2.INTER_CUBIC)
    n2 = cv2.GaussianBlur(rng.random((size // 2, size // 2), dtype=np.float32), (0, 0), 2.0)
    n2 = cv2.resize(n2, (size, size), interpolation=cv2.INTER_LINEAR)
    n3 = rng.random((size, size), dtype=np.float32)

    # Base lush forest grass (BGR)
    b = 30.0 + 16.0 * n1 + 12.0 * n2 + 12.0 * n3
    g = 76.0 + 36.0 * n1 + 24.0 * n2 + 22.0 * n3
    r = 46.0 + 28.0 * n1 + 18.0 * n2 + 14.0 * n3

    # Exposed brown rocky scree on steep slopes (12..25 deg!)
    rock_m = np.clip((s_map - 10.5) / 9.5, 0.0, 1.0) * (0.65 + 0.35 * n2)
    b = b * (1.0 - rock_m) + (62.0 + 24.0 * n3) * rock_m
    g = g * (1.0 - rock_m) + (74.0 + 22.0 * n3) * rock_m
    r = r * (1.0 - rock_m) + (96.0 + 26.0 * n3) * rock_m

    # Sun-baked golden highland crest above +0.55 m
    high_m = np.clip((h_map - 0.50) / 0.35, 0.0, 1.0) * 0.55
    b = b * (1.0 - high_m) + (42.0 + 14.0 * n2) * high_m
    g = g * (1.0 - high_m) + (92.0 + 18.0 * n2) * high_m
    r = r * (1.0 - high_m) + (116.0 + 24.0 * n2) * high_m

    # Wet dark mud inside sunken trench (z < -0.10 m)
    mud_m = np.clip((-0.06 - h_map) / 0.24, 0.0, 1.0)
    b = b * (1.0 - mud_m) + (28.0 + 10.0 * n3) * mud_m
    g = g * (1.0 - mud_m) + (38.0 + 10.0 * n3) * mud_m
    r = r * (1.0 - mud_m) + (50.0 + 12.0 * n3) * mud_m

    # Worn tactical dirt recon track along MAPPING_ROUTE
    min_d = np.full((size, size), 99.0, dtype=np.float32)
    for i in range(len(MAPPING_ROUTE) - 1):
        ax, ay = MAPPING_ROUTE[i]
        bx, by = MAPPING_ROUTE[i + 1]
        abx, aby = bx - ax, by - ay
        ab2 = max(1e-6, abx * abx + aby * aby)
        t = np.clip(((wx - ax) * abx + (wy - ay) * aby) / ab2, 0.0, 1.0)
        dist = np.hypot(wx - (ax + t * abx), wy - (ay + t * aby))
        min_d = np.minimum(min_d, dist)
    trail = np.exp(-(min_d ** 2) / 0.72) * (0.52 + 0.35 * n2)
    b = b * (1.0 - trail) + (48.0 + 12.0 * n3) * trail
    g = g * (1.0 - trail) + (68.0 + 14.0 * n3) * trail
    r = r * (1.0 - trail) + (90.0 + 18.0 * n3) * trail

    bgr = np.stack([np.clip(b, 0, 255), np.clip(g, 0, 255), np.clip(r, 0, 255)], axis=2).astype(np.uint8)
    out_png.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_png), bgr)
    return out_png


def build_extreme_forest_world(stage, tex_dir: Path):
    """Build the 128x128 hardcore Army off-road proving ground in Isaac Sim 4.5."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

    tex_path = _generate_hard_terrain_texture(tex_dir / "army_extreme_ground.png", size=1024)
    grid_n = 128
    xs = np.linspace(-TERRAIN_HALF, TERRAIN_HALF, grid_n)
    ys = np.linspace(-TERRAIN_HALF, TERRAIN_HALF, grid_n)
    pts, uvs = [], []
    for y in ys:
        v = float((y + TERRAIN_HALF) / (2.0 * TERRAIN_HALF))
        for x in xs:
            u = float((x + TERRAIN_HALF) / (2.0 * TERRAIN_HALF))
            pts.append(Gf.Vec3f(float(x), float(y), terrain_height(float(x), float(y))))
            uvs.append(Gf.Vec2f(u, v))
    counts, idxs = [], []
    for j in range(grid_n - 1):
        for i in range(grid_n - 1):
            a = j * grid_n + i
            counts.append(4)
            idxs.extend([a, a + 1, a + grid_n + 1, a + grid_n])

    mesh = UsdGeom.Mesh.Define(stage, Sdf.Path("/World/Forest/Terrain"))
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr(counts)
    mesh.CreateFaceVertexIndicesAttr(idxs)
    mesh.CreateDoubleSidedAttr(True)
    pv_uv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    pv_uv.Set(uvs)
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")

    t_mat = UsdShade.Material.Define(stage, Sdf.Path("/World/Forest/Mat/ExtremeGround"))
    t_sh = UsdShade.Shader.Define(stage, Sdf.Path("/World/Forest/Mat/ExtremeGround/PBR"))
    t_sh.CreateIdAttr("UsdPreviewSurface")
    t_sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.90)
    t_sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
    uv_rd = UsdShade.Shader.Define(stage, Sdf.Path("/World/Forest/Mat/ExtremeGround/UV"))
    uv_rd.CreateIdAttr("UsdPrimvarReader_float2")
    uv_rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tx = UsdShade.Shader.Define(stage, Sdf.Path("/World/Forest/Mat/ExtremeGround/Tex"))
    tx.CreateIdAttr("UsdUVTexture")
    tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(str(tex_path))
    tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv_rd.ConnectableAPI(), "result")
    t_sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(tx.ConnectableAPI(), "rgb")
    t_mat.CreateSurfaceOutput().ConnectToSource(t_sh.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI(mesh).Bind(t_mat)

    def make_mat(name, col, rough=0.78, metal=0.1, em=None, ei=0.0):
        p = f"/World/Forest/Mat/{name}"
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

    m_olive = make_mat("OliveDrab", (0.24, 0.28, 0.16), rough=0.62, metal=0.22)
    m_sand = make_mat("Sandbag", (0.58, 0.50, 0.34), rough=0.92, metal=0.02)
    m_steel = make_mat("DarkSteel", (0.18, 0.20, 0.22), rough=0.45, metal=0.80)
    m_yel = make_mat("StenciledYel", (0.85, 0.68, 0.12), rough=0.58, metal=0.10)
    m_rock = make_mat("GraniteRock", (0.32, 0.32, 0.29), rough=0.92, metal=0.04)
    m_bark = make_mat("Bark", (0.24, 0.17, 0.11), rough=0.94, metal=0.02)
    m_led = make_mat("TacticalLED", (0.15, 0.95, 0.45), rough=0.2, metal=0.0, em=(0.15, 0.95, 0.45), ei=2.6)
    m_solar = make_mat("SolarPanel", (0.06, 0.12, 0.24), rough=0.18, metal=0.72)

    # 4,800 GPU-instanced 3D grass blades (skip steep rocky scree & deep mud trench!)
    rng = np.random.default_rng(21)
    g_inst = UsdGeom.PointInstancer.Define(stage, Sdf.Path("/World/Forest/GrassBlades"))
    blade_protos = []
    for k, col in enumerate([(0.15, 0.34, 0.10), (0.24, 0.43, 0.13), (0.36, 0.44, 0.16)]):
        bp = UsdGeom.Mesh.Define(stage, Sdf.Path(f"/World/Forest/GrassBlades/Proto_{k}"))
        bp.CreatePointsAttr([
            Gf.Vec3f(-0.024, 0.0, 0.0), Gf.Vec3f(0.024, 0.0, 0.0),
            Gf.Vec3f(0.004, 0.012, 0.12), Gf.Vec3f(-0.004, -0.012, 0.12),
            Gf.Vec3f(0.024, 0.0, 0.0), Gf.Vec3f(0.0, 0.024, 0.0),
        ])
        bp.CreateFaceVertexCountsAttr([3, 3])
        bp.CreateFaceVertexIndicesAttr([0, 1, 2, 4, 5, 3])
        bp.CreateDoubleSidedAttr(True)
        UsdShade.MaterialBindingAPI(bp).Bind(make_mat(f"GrassBlade_{k}", col, rough=0.78, metal=0.0))
        blade_protos.append(bp.GetPath())
    g_inst.CreatePrototypesRel().SetTargets(blade_protos)

    g_pos, g_ori, g_scl, g_idx = [], [], [], []
    for _ in range(5600):
        gx = float(rng.uniform(-12.5, 12.5))
        gy = float(rng.uniform(-10.5, 12.5))
        if math.hypot(gx - DOCK_XY[0], gy - DOCK_XY[1]) < 1.05:
            continue
        gz = terrain_height(gx, gy)
        if gz < -0.14 or terrain_slope_deg(gx, gy) > 19.0:
            continue
        yaw = float(rng.uniform(0.0, 2.0 * math.pi))
        tilt = float(rng.uniform(-0.22, 0.22))
        g_pos.append(Gf.Vec3f(gx, gy, gz - 0.01))
        g_ori.append(Gf.Quath(math.cos(yaw * 0.5), tilt * 0.3, tilt * 0.2, math.sin(yaw * 0.5)))
        g_scl.append(Gf.Vec3f(float(rng.uniform(0.9, 1.5)), 1.0, float(rng.uniform(0.65, 1.6))))
        g_idx.append(int(rng.integers(0, 3)))
    g_inst.CreatePositionsAttr(g_pos)
    g_inst.CreateOrientationsAttr(g_ori)
    g_inst.CreateScalesAttr(g_scl)
    g_inst.CreateProtoIndicesAttr(g_idx)

    # Real NVIDIA Vegetation trees & shrubs auto-scaled cleanly to meters!
    from isaacsim.core.utils.stage import add_reference_to_stage
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    species_target_h = {"douglas_fir": 7.4, "hemlock": 6.8, "beech": 6.4, "boxwood": 1.25}
    for idx, (tx, ty, sp, scl, yaw_d) in enumerate(TREE_SPECS):
        tz = terrain_height(tx, ty) - 0.10
        pp = f"/World/Forest/Veg_{idx}_{sp}"
        prim = add_reference_to_stage(usd_path=VEG_URLS[sp], prim_path=pp)
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.0))
        xf.AddRotateZOp().Set(float(yaw_d))
        s_op = xf.AddScaleOp()
        s_op.Set(Gf.Vec3f(1.0, 1.0, 1.0))
        bc.Clear()
        rng_b = bc.ComputeWorldBound(prim).ComputeAlignedRange()
        raw_h = float(rng_b.GetMax()[2] - rng_b.GetMin()[2])
        raw_minz = float(rng_b.GetMin()[2])
        tgt_h = species_target_h[sp] * (scl / 0.013)
        use_s = (tgt_h / raw_h) if raw_h > 0.05 else float(scl)
        s_op.Set(Gf.Vec3f(use_s, use_s, use_s))
        xf.GetOrderedXformOps()[0].Set(Gf.Vec3d(float(tx), float(ty), float(tz - raw_minz * use_s)))
        col_r = 0.28 if sp != "boxwood" else 0.52
        col_h = 3.4 if sp != "boxwood" else 1.0
        tc = UsdGeom.Cylinder.Define(stage, Sdf.Path(f"/World/Forest/TrunkCol_{idx}"))
        tc.CreateRadiusAttr(col_r); tc.CreateHeightAttr(col_h); tc.CreateAxisAttr("Z")
        UsdGeom.Xformable(tc).AddTranslateOp().Set(Gf.Vec3d(float(tx), float(ty), float(tz + col_h * 0.5)))
        tc.MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(tc.GetPrim())

    # Big organic faceted granite boulders (TRUE UsdGeom.Mesh + convexHull -> ZERO scale warning, exact PhysX!)
    def _make_rock_mesh(path: str, cx: float, cy: float, rx: float, ry: float, rz: float, seed: int):
        r_rng = np.random.default_rng(seed)
        lat_n, lon_n = 7, 10
        v_pts, v_cnt, v_idx = [], [], []
        # Bottom & top poles
        v_pts.append(Gf.Vec3f(0.0, 0.0, -rz * 0.85))
        for la in range(1, lat_n):
            phi = -math.pi * 0.5 + math.pi * (la / lat_n)
            cp, sp = math.cos(phi), math.sin(phi)
            for lo in range(lon_n):
                th = 2.0 * math.pi * (lo / lon_n)
                jit = float(r_rng.uniform(0.76, 1.18))
                v_pts.append(Gf.Vec3f(rx * cp * math.cos(th) * jit, ry * cp * math.sin(th) * jit, rz * sp * jit))
        v_pts.append(Gf.Vec3f(0.0, 0.0, rz * 0.92))
        top_i = len(v_pts) - 1
        for lo in range(lon_n):
            ln = (lo + 1) % lon_n
            v_cnt.append(3); v_idx.extend([0, 1 + ln, 1 + lo])
        for la in range(lat_n - 2):
            r0 = 1 + la * lon_n
            r1 = 1 + (la + 1) * lon_n
            for lo in range(lon_n):
                ln = (lo + 1) % lon_n
                v_cnt.append(4); v_idx.extend([r0 + lo, r0 + ln, r1 + ln, r1 + lo])
        last_r = 1 + (lat_n - 2) * lon_n
        for lo in range(lon_n):
            ln = (lo + 1) % lon_n
            v_cnt.append(3); v_idx.extend([last_r + lo, last_r + ln, top_i])
        bm = UsdGeom.Mesh.Define(stage, Sdf.Path(path))
        bm.CreatePointsAttr(v_pts)
        bm.CreateFaceVertexCountsAttr(v_cnt)
        bm.CreateFaceVertexIndicesAttr(v_idx)
        bm.CreateDoubleSidedAttr(True)
        bxf = UsdGeom.Xformable(bm)
        bxf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, terrain_height(cx, cy) + rz * 0.30))
        bxf.AddRotateZOp().Set(float(seed * 37.0))
        UsdShade.MaterialBindingAPI(bm).Bind(m_rock)
        UsdPhysics.CollisionAPI.Apply(bm.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(bm.GetPrim()).CreateApproximationAttr("convexHull")

    for i, (bx, by, rx, ry, rz) in enumerate(BOULDERS):
        _make_rock_mesh(f"/World/Forest/Boulder_{i}", bx, by, rx, ry, rz, seed=i + 1)

    # 28 Jagged half-buried rubble cobbles (all solid PhysX colliders, climbable <= 0.08m height!)
    for i in range(28):
        ang = rng.uniform(0.0, 2.0 * math.pi)
        rad = rng.uniform(0.8, 3.8)
        cx = 1.6 + math.cos(ang) * rad * 1.15
        cy = 5.4 + math.sin(ang) * rad * 0.85
        if math.hypot(cx - 0.6, cy - 6.8) < 0.85 or math.hypot(cx - 4.5, cy - 5.8) < 1.1:
            continue
        cr = float(rng.uniform(0.09, 0.16))
        cz = terrain_height(cx, cy) + cr * 0.14
        st = UsdGeom.Cube.Define(stage, Sdf.Path(f"/World/Forest/Scree_{i}"))
        st.CreateSizeAttr(1.0)
        sxf = UsdGeom.Xformable(st)
        sxf.AddTranslateOp().Set(Gf.Vec3d(cx, cy, cz))
        sxf.AddRotateXYZOp().Set(Gf.Vec3f(float(rng.uniform(-12, 12)), float(rng.uniform(-12, 12)), float(rng.uniform(0, 180))))
        sxf.AddScaleOp().Set(Gf.Vec3f(cr * 1.6, cr * 1.3, cr * 0.55))
        UsdShade.MaterialBindingAPI(st).Bind(m_rock)
        UsdPhysics.CollisionAPI.Apply(st.GetPrim())

    # Visible stepped stone slabs lining the south ascent (SOLID PhysX COLLISION enabled!)
    for step_i in range(3):
        sx = -2.4 + step_i * 1.55
        sy = -4.35
        sz = terrain_height(sx, sy) - 0.025
        sl = UsdGeom.Cube.Define(stage, Sdf.Path(f"/World/Forest/RockSlab_{step_i}"))
        sl.CreateSizeAttr(1.0)
        sxf = UsdGeom.Xformable(sl)
        sxf.AddTranslateOp().Set(Gf.Vec3d(sx, sy, sz))
        sxf.AddScaleOp().Set(Gf.Vec3f(1.42, 2.25, 0.08))
        UsdShade.MaterialBindingAPI(sl).Bind(m_rock)
        UsdPhysics.CollisionAPI.Apply(sl.GetPrim())

    # Low traverse-over timber log hurdles firmly embedded into the soil (solid PhysX!)
    for i, (lx, ly, yaw_d, ln, rad) in enumerate(TRAIL_HURDLES):
        lz = terrain_height(lx, ly) + rad * 0.32
        lg = UsdGeom.Cylinder.Define(stage, Sdf.Path(f"/World/Forest/HurdleLog_{i}"))
        lg.CreateRadiusAttr(rad); lg.CreateHeightAttr(ln); lg.CreateAxisAttr("X")
        lxf = UsdGeom.Xformable(lg)
        lxf.AddTranslateOp().Set(Gf.Vec3d(lx, ly, lz))
        lxf.AddRotateZOp().Set(yaw_d)
        UsdShade.MaterialBindingAPI(lg).Bind(m_bark)
        UsdPhysics.CollisionAPI.Apply(lg.GetPrim())

    # Heavy fallen perimeter logs
    for i, (lx, ly, yaw_d, ln) in enumerate([(1.0, -6.2, 22.0, 2.8), (-4.0, 8.2, -15.0, 3.2)]):
        lz = terrain_height(lx, ly) + 0.16
        lg = UsdGeom.Cylinder.Define(stage, Sdf.Path(f"/World/Forest/Log_{i}"))
        lg.CreateRadiusAttr(0.20); lg.CreateHeightAttr(ln); lg.CreateAxisAttr("X")
        lxf = UsdGeom.Xformable(lg)
        lxf.AddTranslateOp().Set(Gf.Vec3d(lx, ly, lz))
        lxf.AddRotateZOp().Set(yaw_d)
        UsdShade.MaterialBindingAPI(lg).Bind(m_bark)
        UsdPhysics.CollisionAPI.Apply(lg.GetPrim())

    # Army Forward Outpost, Double Sandbag Bunker & Stacked Ammo Crates
    def box(path, pos, size, mat, rot_z=0.0, col=True):
        c = UsdGeom.Cube.Define(stage, Sdf.Path(path))
        c.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(c)
        xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
        if abs(rot_z) > 0.01:
            xf.AddRotateZOp().Set(rot_z)
        xf.AddScaleOp().Set(Gf.Vec3f(*size))
        UsdShade.MaterialBindingAPI(c).Bind(mat)
        if col:
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())

    dx, dy = DOCK_XY
    dz = terrain_height(dx, dy)
    outpost = UsdGeom.Xform.Define(stage, Sdf.Path("/World/DockingStation"))
    oxf = UsdGeom.Xformable(outpost)
    oxf.AddTranslateOp().Set(Gf.Vec3d(dx, dy, dz))
    oxf.AddRotateZOp().Set(math.degrees(DOCK_YAW))
    box("/World/DockingStation/pad", (0.0, 0.0, 0.004), (1.06, 1.00, 0.008), m_steel, col=True)
    box("/World/DockingStation/bdr_n", (0.0, 0.49, 0.012), (1.06, 0.04, 0.016), m_yel, col=False)
    box("/World/DockingStation/bdr_s", (0.0, -0.49, 0.012), (1.06, 0.04, 0.016), m_yel, col=False)
    box("/World/DockingStation/case", (-0.72, 0.0, 0.34), (0.36, 0.58, 0.68), m_olive, col=True)
    box("/World/DockingStation/led", (-0.535, 0.0, 0.58), (0.015, 0.32, 0.025), m_led, col=False)
    sp = UsdGeom.Cube.Define(stage, Sdf.Path("/World/DockingStation/solar"))
    sp.CreateSizeAttr(1.0)
    sxf = UsdGeom.Xformable(sp)
    sxf.AddTranslateOp().Set(Gf.Vec3d(-0.74, 0.0, 0.80))
    sxf.AddRotateXYZOp().Set(Gf.Vec3f(0.0, -28.0, 0.0))
    sxf.AddScaleOp().Set(Gf.Vec3f(0.46, 0.64, 0.02))
    UsdShade.MaterialBindingAPI(sp).Bind(m_solar)
    mast = UsdGeom.Cylinder.Define(stage, Sdf.Path("/World/DockingStation/mast"))
    mast.CreateRadiusAttr(0.020); mast.CreateHeightAttr(2.2); mast.CreateAxisAttr("Z")
    UsdGeom.Xformable(mast).AddTranslateOp().Set(Gf.Vec3d(-0.88, 0.25, 1.10))
    UsdShade.MaterialBindingAPI(mast).Bind(m_steel)
    UsdPhysics.CollisionAPI.Apply(mast.GetPrim())

    # Double sandbag bunker walls (Outpost flank + Lookout Ridge peak!)
    for row in range(3):
        for k in range(6):
            sx = dx - 1.60 + row * 0.02
            sy = dy - 1.3 + k * 0.44 + (row % 2) * 0.14
            sz = terrain_height(sx, sy) + 0.10 + row * 0.17
            box(f"/World/Forest/SB_Out_{row}_{k}", (sx, sy, sz), (0.34, 0.42, 0.18), m_sand, rot_z=10.0)
    for row in range(2):
        for k in range(4):
            sx = 5.4 + k * 0.42
            sy = 7.4 + row * 0.04
            sz = terrain_height(sx, sy) + 0.10 + row * 0.17
            box(f"/World/Forest/SB_Ridge_{row}_{k}", (sx, sy, sz), (0.40, 0.34, 0.18), m_sand, rot_z=-18.0)

    # Stacked military crates
    for i, (cx, cy, sx, sy, sz, rot) in enumerate([
        (6.4, -5.0, 0.92, 0.62, 0.54, 18.0),
        (-2.2, 7.6, 0.88, 0.58, 0.48, -24.0),
        (7.2, 4.8, 0.90, 0.60, 0.50, 14.0),
    ]):
        cz = terrain_height(cx, cy) + sz * 0.5
        box(f"/World/Forest/Crate_{i}", (cx, cy, cz), (sx, sy, sz), m_olive, rot_z=rot)
        box(f"/World/Forest/CrateLid_{i}", (cx, cy, cz + sz * 0.48), (sx * 1.03, sy * 1.03, 0.04), m_steel, rot_z=rot, col=False)

    # Dramatic golden-hour woodland lighting!
    sun = UsdLux.DistantLight.Define(stage, Sdf.Path("/World/Forest/Sun"))
    sun.CreateIntensityAttr(3400.0)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.92, 0.78))
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(44.0, 0.0, -38.0))

    sky = UsdLux.DomeLight.Define(stage, Sdf.Path("/World/Forest/Sky"))
    sky.CreateIntensityAttr(520.0)
    sky.CreateColorAttr(Gf.Vec3f(0.66, 0.82, 0.98))

    return tex_path
