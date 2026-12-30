#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Procedural 3D Industrial Robotics Factory USD World Builder for NVIDIA Isaac Sim 4.5+.
Zero Nucleus/internet dependency — loads instantly on RTX 4050 (6 GB VRAM) with rich
PBR materials, realistic collisions for RTX SICK_multiScan136 3D LiDAR, and a glowing
Docking Station!

Factory footprint: 20 m x 16 m  (X in [-4.0, +16.0], Y in [-8.0, +8.0], Z in [0.0, 4.8])
"""

from __future__ import annotations

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

FACTORY_BOUNDS = (-4.0, 16.0, -8.0, 8.0)  # xmin, xmax, ymin, ymax
WALL_H = 4.4


def _make_mat(stage, path: str, color, roughness=0.55, metallic=0.1, emissive=None, em_int=0.0):
    mat = UsdShade.Material.Define(stage, Sdf.Path(path))
    sh = UsdShade.Shader.Define(stage, Sdf.Path(f"{path}/PreviewSurface"))
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic))
    if emissive is not None:
        sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(*(c * em_int for c in emissive))
        )
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return mat


def _box(stage, path: str, pos, size, mat, collide=True, yaw_deg=0.0):
    cube = UsdGeom.Cube.Define(stage, Sdf.Path(path))
    cube.CreateSizeAttr(1.0)
    xf = UsdGeom.Xformable(cube)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    if abs(yaw_deg) > 1e-4:
        xf.AddRotateZOp().Set(float(yaw_deg))
    xf.AddScaleOp().Set(Gf.Vec3f(*size))
    UsdShade.MaterialBindingAPI(cube).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def _cyl(stage, path: str, pos, radius, height, mat, collide=True):
    c = UsdGeom.Cylinder.Define(stage, Sdf.Path(path))
    c.CreateRadiusAttr(float(radius))
    c.CreateHeightAttr(float(height))
    c.CreateAxisAttr("Z")
    xf = UsdGeom.Xformable(c)
    xf.AddTranslateOp().Set(Gf.Vec3d(*pos))
    UsdShade.MaterialBindingAPI(c).Bind(mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def _build_pallet_rack(stage, root: str, cx: float, cy: float, length: float, depth: float, mats):
    """3-tier industrial warehouse rack with blue uprights, orange beams & crates."""
    UsdGeom.Xform.Define(stage, Sdf.Path(root))
    xs = [cx - length * 0.5 + 0.08, cx, cx + length * 0.5 - 0.08]
    ys = [cy - depth * 0.5 + 0.06, cy + depth * 0.5 - 0.06]
    h = 3.1
    for ix, x in enumerate(xs):
        for iy, y in enumerate(ys):
            _box(stage, f"{root}/upright_{ix}_{iy}", (x, y, h * 0.5), (0.10, 0.10, h), mats["rack_blue"])
    levels = [0.22, 1.25, 2.28]
    for li, lz in enumerate(levels):
        for iy, y in enumerate(ys):
            _box(stage, f"{root}/beam_{li}_{iy}", (cx, y, lz), (length, 0.08, 0.11), mats["rack_orange"])
        _box(stage, f"{root}/deck_{li}", (cx, cy, lz + 0.04), (length - 0.06, depth - 0.06, 0.03), mats["wood"])
    # Crates & pallets on each shelf (multi-elevation 3D LiDAR signatures!)
    crate_specs = [
        (-1.6, 0.22, 0.90, 0.80, 0.62, "cardboard"),
        (-0.4, 0.22, 0.78, 0.76, 0.52, "crate_green"),
        (0.95, 0.22, 0.92, 0.82, 0.72, "cardboard"),
        (-1.4, 1.25, 0.86, 0.78, 0.56, "crate_teal"),
        (0.15, 1.25, 0.96, 0.82, 0.64, "cardboard"),
        (1.55, 1.25, 0.76, 0.76, 0.58, "wood"),
        (-0.9, 2.28, 1.05, 0.84, 0.62, "cardboard"),
        (0.9, 2.28, 0.90, 0.80, 0.56, "crate_green"),
    ]
    for idx, (dx, lz, sx, sy, sz, mk) in enumerate(crate_specs):
        if abs(dx) < length * 0.44:
            _box(stage, f"{root}/cargo_{idx}", (cx + dx, cy, lz + 0.055 + sz * 0.5), (sx, sy, sz), mats[mk])


def _build_docking_station(stage, root: str, mats):
    """Autonomous hexapod docking & wireless charging bay at (0.0, 0.0)."""
    UsdGeom.Xform.Define(stage, Sdf.Path(root))
    # Ultra-thin flush pad (visual only so 11 spikes sit strictly at Z=0!)
    _box(stage, f"{root}/pad_base", (0.0, 0.0, 0.002), (1.35, 1.35, 0.004), mats["dock_dark"], collide=False)
    # Glowing cyan dock rails on N/S/W sides (open East exit toward factory!)
    _box(stage, f"{root}/rail_n", (-0.05, 0.65, 0.015), (1.25, 0.05, 0.03), mats["glow_cyan"], collide=False)
    _box(stage, f"{root}/rail_s", (-0.05, -0.65, 0.015), (1.25, 0.05, 0.03), mats["glow_cyan"], collide=False)
    _box(stage, f"{root}/rail_w", (-0.65, 0.0, 0.015), (0.05, 1.30, 0.03), mats["glow_cyan"], collide=False)
    # Charging gantry arch behind dock (X = -0.95 — clears hexapod easily!)
    _box(stage, f"{root}/arch_l", (-0.98, 0.72, 0.62), (0.20, 0.22, 1.24), mats["steel_dark"])
    _box(stage, f"{root}/arch_r", (-0.98, -0.72, 0.62), (0.20, 0.22, 1.24), mats["steel_dark"])
    _box(stage, f"{root}/arch_top", (-0.98, 0.0, 1.18), (0.24, 1.66, 0.20), mats["steel_dark"])
    _box(stage, f"{root}/arch_led", (-0.85, 0.0, 1.18), (0.03, 1.25, 0.06), mats["glow_emerald"], collide=False)
    _box(stage, f"{root}/charger_console", (-1.18, 0.0, 0.55), (0.34, 0.85, 1.10), mats["machine_body"])
    _cyl(stage, f"{root}/beacon_l", (-0.98, 0.72, 1.32), 0.06, 0.16, mats["glow_cyan"], collide=False)
    _cyl(stage, f"{root}/beacon_r", (-0.98, -0.72, 1.32), 0.06, 0.16, mats["glow_cyan"], collide=False)


def _build_conveyor_line(stage, root: str, cx: float, cy: float, length: float, mats):
    """Dual industrial belt conveyor line with crates and control pedestal."""
    UsdGeom.Xform.Define(stage, Sdf.Path(root))
    _box(stage, f"{root}/belt", (cx, cy, 0.82), (length, 0.92, 0.10), mats["belt_black"])
    _box(stage, f"{root}/rail_n", (cx, cy + 0.49, 0.90), (length, 0.05, 0.12), mats["steel_mid"])
    _box(stage, f"{root}/rail_s", (cx, cy - 0.49, 0.90), (length, 0.05, 0.12), mats["steel_mid"])
    for i in range(4):
        lx = cx - length * 0.42 + i * (length * 0.28)
        _box(stage, f"{root}/leg_{i}_n", (lx, cy + 0.36, 0.40), (0.08, 0.08, 0.80), mats["steel_dark"])
        _box(stage, f"{root}/leg_{i}_s", (lx, cy - 0.36, 0.40), (0.08, 0.08, 0.80), mats["steel_dark"])
    # Cargo boxes sitting along the belt
    for idx, (dx, sz, mk) in enumerate([(-1.7, 0.44, "cardboard"), (-0.3, 0.38, "crate_teal"), (1.2, 0.50, "crate_green")]):
        _box(stage, f"{root}/box_{idx}", (cx + dx, cy, 0.87 + sz * 0.5), (0.58, 0.56, sz), mats[mk])
    _box(stage, f"{root}/ctrl_ped", (cx - length * 0.5 - 0.35, cy + 0.1, 0.65), (0.35, 0.45, 1.30), mats["machine_body"])
    _box(stage, f"{root}/ctrl_scr", (cx - length * 0.5 - 0.16, cy + 0.1, 1.05), (0.03, 0.32, 0.22), mats["glow_cyan"], collide=False)


def _build_cnc_cell(stage, root: str, cx: float, cy: float, mats):
    """CNC machining enclosure with safety amber frame, viewport & tool cabinet."""
    UsdGeom.Xform.Define(stage, Sdf.Path(root))
    _box(stage, f"{root}/main_body", (cx, cy, 1.15), (3.1, 2.0, 2.3), mats["machine_body"])
    _box(stage, f"{root}/top_cap", (cx, cy, 2.36), (3.2, 2.1, 0.14), mats["steel_dark"])
    _box(stage, f"{root}/window", (cx, cy + 1.01, 1.35), (1.35, 0.04, 0.72), mats["glass_tint"], collide=False)
    _box(stage, f"{root}/stripe", (cx, cy + 1.01, 0.65), (3.12, 0.04, 0.14), mats["safety_yellow"], collide=False)
    _box(stage, f"{root}/panel", (cx - 1.56, cy + 0.45, 1.35), (0.04, 0.55, 0.75), mats["glow_amber"], collide=False)
    _cyl(stage, f"{root}/status_tower", (cx - 1.3, cy + 0.75, 2.65), 0.06, 0.42, mats["glow_emerald"], collide=False)
    # Side tool workbench
    _box(stage, f"{root}/bench", (cx + 2.3, cy + 0.2, 0.46), (1.0, 1.3, 0.92), mats["rack_orange"])


def build_factory_world(stage: Usd.Stage, save_usd: str | None = None):
    """Populate the current USD stage with the complete 20 m x 16 m industrial factory."""
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    root = "/World/Factory"
    UsdGeom.Xform.Define(stage, Sdf.Path(root))

    # Rich PBR palette (distinct contrast in RTX viewport!)
    mats = {
        "floor": _make_mat(stage, f"{root}/Mat/Floor", (0.20, 0.22, 0.25), roughness=0.72, metallic=0.05),
        "lane_yellow": _make_mat(stage, f"{root}/Mat/LaneYellow", (0.95, 0.76, 0.08), roughness=0.5),
        "wall": _make_mat(stage, f"{root}/Mat/Wall", (0.38, 0.42, 0.48), roughness=0.80, metallic=0.08),
        "wall_trim": _make_mat(stage, f"{root}/Mat/WallTrim", (0.22, 0.26, 0.31), roughness=0.65, metallic=0.3),
        "steel_dark": _make_mat(stage, f"{root}/Mat/SteelDark", (0.14, 0.16, 0.19), roughness=0.45, metallic=0.75),
        "steel_mid": _make_mat(stage, f"{root}/Mat/SteelMid", (0.42, 0.46, 0.52), roughness=0.38, metallic=0.82),
        "rack_blue": _make_mat(stage, f"{root}/Mat/RackBlue", (0.10, 0.30, 0.68), roughness=0.42, metallic=0.45),
        "rack_orange": _make_mat(stage, f"{root}/Mat/RackOrange", (0.92, 0.40, 0.08), roughness=0.45, metallic=0.3),
        "wood": _make_mat(stage, f"{root}/Mat/Wood", (0.64, 0.48, 0.28), roughness=0.82),
        "cardboard": _make_mat(stage, f"{root}/Mat/Cardboard", (0.72, 0.56, 0.36), roughness=0.88),
        "crate_green": _make_mat(stage, f"{root}/Mat/CrateGreen", (0.18, 0.52, 0.34), roughness=0.55),
        "crate_teal": _make_mat(stage, f"{root}/Mat/CrateTeal", (0.14, 0.52, 0.64), roughness=0.52),
        "safety_yellow": _make_mat(stage, f"{root}/Mat/SafetyYellow", (0.98, 0.78, 0.06), roughness=0.45),
        "belt_black": _make_mat(stage, f"{root}/Mat/BeltBlack", (0.09, 0.09, 0.10), roughness=0.78),
        "machine_body": _make_mat(stage, f"{root}/Mat/MachineBody", (0.28, 0.33, 0.39), roughness=0.42, metallic=0.4),
        "dock_dark": _make_mat(stage, f"{root}/Mat/DockDark", (0.08, 0.12, 0.17), roughness=0.38, metallic=0.5),
        "glass_tint": _make_mat(stage, f"{root}/Mat/GlassTint", (0.14, 0.36, 0.48), roughness=0.12, metallic=0.6),
        "drum_red": _make_mat(stage, f"{root}/Mat/DrumRed", (0.76, 0.18, 0.16), roughness=0.45, metallic=0.35),
        "glow_cyan": _make_mat(stage, f"{root}/Mat/GlowCyan", (0.1, 0.9, 1.0), emissive=(0.1, 0.9, 1.0), em_int=3.2),
        "glow_emerald": _make_mat(stage, f"{root}/Mat/GlowEmerald", (0.1, 0.95, 0.52), emissive=(0.1, 0.95, 0.52), em_int=2.8),
        "glow_amber": _make_mat(stage, f"{root}/Mat/GlowAmber", (1.0, 0.65, 0.12), emissive=(1.0, 0.65, 0.12), em_int=2.0),
    }

    # Lighting: bright crisp industrial hall (dome + angled key light + overhead bay lights)
    dome = UsdLux.DomeLight.Define(stage, Sdf.Path(f"{root}/Lights/Dome"))
    dome.CreateIntensityAttr(420.0)
    dome.CreateColorAttr(Gf.Vec3f(0.84, 0.90, 1.0))

    sun = UsdLux.DistantLight.Define(stage, Sdf.Path(f"{root}/Lights/KeyLight"))
    sun.CreateIntensityAttr(1600.0)
    sun.CreateColorAttr(Gf.Vec3f(1.0, 0.96, 0.90))
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-42.0, 22.0, 18.0))

    for ix, lx in enumerate((0.0, 6.0, 12.0)):
        for iy, ly in enumerate((-4.0, 4.0)):
            rl = UsdLux.RectLight.Define(stage, Sdf.Path(f"{root}/Lights/Bay_{ix}_{iy}"))
            rl.CreateWidthAttr(2.4)
            rl.CreateHeightAttr(0.8)
            rl.CreateIntensityAttr(4500.0)
            rl.CreateColorAttr(Gf.Vec3f(0.95, 0.98, 1.0))
            UsdGeom.Xformable(rl).AddTranslateOp().Set(Gf.Vec3d(lx, ly, 4.2))

    # Concrete floor visual overlay (collision handled by World ground plane at Z=0, mu=1.8!)
    _box(stage, f"{root}/floor_slab", (6.0, 0.0, -0.025), (20.4, 16.4, 0.05), mats["floor"], collide=False)

    # Yellow safety walkway perimeter stripes
    _box(stage, f"{root}/lane_n", (6.2, 4.2, 0.002), (16.5, 0.14, 0.004), mats["lane_yellow"], collide=False)
    _box(stage, f"{root}/lane_s", (6.2, -4.2, 0.002), (16.5, 0.14, 0.004), mats["lane_yellow"], collide=False)
    _box(stage, f"{root}/lane_e", (14.4, 0.0, 0.002), (0.14, 8.54, 0.004), mats["lane_yellow"], collide=False)
    _box(stage, f"{root}/lane_w", (-2.0, 0.0, 0.002), (0.14, 8.54, 0.004), mats["lane_yellow"], collide=False)

    # Perimeter walls (exact 20 m x 16 m enclosed factory for crisp 360° MultiScan returns!)
    xmin, xmax, ymin, ymax = FACTORY_BOUNDS
    cx, cy = 0.5 * (xmin + xmax), 0.5 * (ymin + ymax)
    lx, ly = xmax - xmin, ymax - ymin
    t = 0.30
    _box(stage, f"{root}/Walls/north", (cx, ymax + t * 0.5, WALL_H * 0.5), (lx + 2 * t, t, WALL_H), mats["wall"])
    _box(stage, f"{root}/Walls/south", (cx, ymin - t * 0.5, WALL_H * 0.5), (lx + 2 * t, t, WALL_H), mats["wall"])
    _box(stage, f"{root}/Walls/west", (xmin - t * 0.5, cy, WALL_H * 0.5), (t, ly, WALL_H), mats["wall"])
    _box(stage, f"{root}/Walls/east", (xmax + t * 0.5, cy, WALL_H * 0.5), (t, ly, WALL_H), mats["wall"])
    # Lower wainscoting trim strip for rich industrial look
    _box(stage, f"{root}/Walls/trim_n", (cx, ymax - 0.02, 0.55), (lx, 0.05, 1.1), mats["wall_trim"], collide=False)
    _box(stage, f"{root}/Walls/trim_s", (cx, ymin + 0.02, 0.55), (lx, 0.05, 1.1), mats["wall_trim"], collide=False)
    _box(stage, f"{root}/Walls/trim_w", (xmin + 0.02, cy, 0.55), (0.05, ly, 1.1), mats["wall_trim"], collide=False)
    # East loading bay roll-up door
    _box(stage, f"{root}/Walls/bay_door", (xmax - 0.03, 0.0, 1.85), (0.08, 4.4, 3.7), mats["steel_mid"], collide=False)
    _box(stage, f"{root}/Walls/bay_frame_n", (xmax - 0.08, 2.35, 1.85), (0.16, 0.25, 3.7), mats["safety_yellow"])
    _box(stage, f"{root}/Walls/bay_frame_s", (xmax - 0.08, -2.35, 1.85), (0.16, 0.25, 3.7), mats["safety_yellow"])

    # Overhead steel ceiling trusses (visual + 3D LiDAR high-elevation returns!)
    for idx, tx in enumerate((-2.0, 2.5, 7.0, 11.5, 14.8)):
        _box(stage, f"{root}/Truss/beam_{idx}", (tx, 0.0, 4.15), (0.22, ly, 0.30), mats["steel_dark"], collide=False)

    # Central structural column + safety bollards (creates rich A* loop parallax!)
    _box(stage, f"{root}/Center/column", (5.8, 0.0, WALL_H * 0.5), (0.72, 0.72, WALL_H), mats["steel_dark"])
    _box(stage, f"{root}/Center/col_base", (5.8, 0.0, 0.48), (0.86, 0.86, 0.96), mats["safety_yellow"])
    for bi, (bx, by) in enumerate([(4.95, 0.85), (6.65, 0.85), (4.95, -0.85), (6.65, -0.85)]):
        _cyl(stage, f"{root}/Center/bollard_{bi}", (bx, by, 0.45), 0.075, 0.90, mats["safety_yellow"])

    # 1. Autonomous Docking Station at (0.0, 0.0)
    _build_docking_station(stage, f"{root}/DockingStation", mats)

    # 2. North 3-tier Pallet Racks (multi-elevation 3D LiDAR returns!)
    _build_pallet_rack(stage, f"{root}/Rack_A", 3.6, 6.2, 5.2, 1.15, mats)
    _build_pallet_rack(stage, f"{root}/Rack_B", 10.6, 6.2, 5.2, 1.15, mats)

    # 3. South Conveyor Line + CNC Machining Cell
    _build_conveyor_line(stage, f"{root}/Conveyor_Line", 3.8, -5.8, 5.4, mats)
    _build_cnc_cell(stage, f"{root}/CNC_Cell", 10.6, -5.7, mats)

    # 4. West electrical cabinets flanking the docking station
    _box(stage, f"{root}/West/elec_n", (-3.35, 4.4, 1.05), (0.65, 1.8, 2.1), mats["machine_body"])
    _box(stage, f"{root}/West/elec_s", (-3.35, -4.4, 1.05), (0.65, 1.8, 2.1), mats["machine_body"])
    _cyl(stage, f"{root}/West/drum_0", (-2.6, 2.8, 0.45), 0.30, 0.90, mats["drum_red"])
    _cyl(stage, f"{root}/West/drum_1", (-2.6, 2.05, 0.45), 0.30, 0.90, mats["rack_blue"])

    # 5. East loading bay staging pallets & drums
    _box(stage, f"{root}/East/pallet_n", (14.5, 3.3, 0.50), (1.35, 1.25, 1.00), mats["cardboard"])
    _box(stage, f"{root}/East/pallet_n2", (14.5, 3.3, 1.32), (0.95, 0.95, 0.64), mats["crate_teal"])
    _box(stage, f"{root}/East/pallet_s", (14.5, -3.3, 0.46), (1.30, 1.30, 0.92), mats["wood"])
    _cyl(stage, f"{root}/East/drum_0", (14.1, -1.9, 0.45), 0.29, 0.90, mats["drum_red"])
    _cyl(stage, f"{root}/East/drum_1", (14.8, -1.9, 0.45), 0.29, 0.90, mats["drum_red"])

    if save_usd:
        stage.GetRootLayer().Export(save_usd)
        print(f"[factory_world] Exported 3D factory USD -> {save_usd}")
    return root
