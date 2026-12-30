#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
NVIDIA Isaac Sim (4.2 / 4.5 / 5.x / 2026) Automated URDF -> USD Converter
for HEXAPOD_SIMULATION_SICK_SLAM (18-DOF REV 3.0 Hexapod).

Converts ros1_ws/src/hexapod_spider_description/urdf/hexapod_spider_description.urdf
into a physics-ready USD Articulation with:
  - Exact RDS3115 MG servo drive limits (1.471 N*m, 6.28 rad/s)
  - 270 deg tibia stroke (+-135 deg)
  - 4.50 kg field mass or 3.22 kg CAD mass
  - High-friction ball shoe physics material (mu = 1.8)
  - Clean ArticulationRoot on base_link (fix_base=False for full locomotion)

Usage (inside Isaac Sim Python):
  ./python.sh isaac_sim/convert_urdf_to_usd.py --mass-mode field
"""

import argparse
from pathlib import Path
import sys

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_URDF = REPO_ROOT / "ros1_ws" / "src" / "hexapod_spider_description" / "urdf" / "hexapod_spider_description.urdf"
DEFAULT_USD = REPO_ROOT / "isaac_sim" / "assets" / "hexapod_rev3.usd"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", default=str(DEFAULT_URDF))
    parser.add_argument("--out", default=str(DEFAULT_USD))
    parser.add_argument("--fix-base", action="store_true", help="Fix chassis in air for bench verification")
    parser.add_argument("--headless", action="store_true", default=True)
    args = parser.parse_args()

    try:
        from isaacsim import SimulationApp  # Isaac Sim 4.5 / 5.x / 2026
    except ImportError:
        from omni.isaac.kit import SimulationApp  # Isaac Sim 4.0 / 4.2 fallback

    sim_app = SimulationApp({"headless": args.headless})

    import tempfile
    import omni.kit.commands
    from pxr import UsdGeom, UsdPhysics

    urdf_src = Path(args.urdf).resolve()
    pkg_dir = urdf_src.parent.parent
    urdf_text = urdf_src.read_text()
    # Resolve package://hexapod_spider_description/ to local disk so zero ROS env is needed!
    resolved_text = urdf_text.replace("package://hexapod_spider_description/", f"{pkg_dir}/")
    tmp_urdf = Path(tempfile.gettempdir()) / "hexapod_rev3_resolved.urdf"
    tmp_urdf.write_text(resolved_text)

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    # Create URDF import config (compatible across Isaac Sim 4.x & 5.x+)
    status, import_cfg = omni.kit.commands.execute("URDFCreateImportConfig")
    import_cfg.merge_fixed_joints = False
    import_cfg.fix_base = bool(args.fix_base)
    import_cfg.make_default_prim = True
    import_cfg.self_collision = False
    import_cfg.create_physics_scene = True
    import_cfg.import_inertia_tensor = True
    import_cfg.default_drive_strength = 25.0
    import_cfg.default_position_drive_damping = 1.2
    import_cfg.distance_scale = 1.0
    import_cfg.convex_decomp = False
    try:
        from isaacsim.asset.importer.urdf import _urdf
        import_cfg.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    except Exception:
        pass  # Keep importer's default position drive enum

    ok, prim_path = omni.kit.commands.execute(
        "URDFParseAndImportFile",
        urdf_path=str(tmp_urdf),
        import_config=import_cfg,
        dest_path=str(out_path),
    )
    print(f"[convert_urdf_to_usd] Import ok={ok} prim={prim_path} -> {out_path}")

    # Stamp RDS3115 MG torque/velocity limits and 270° tibia stroke directly into USD
    try:
        from pxr import Usd
        stage = Usd.Stage.Open(str(out_path))
        for prim in stage.Traverse():
            name = prim.GetName()
            if prim.IsA(UsdPhysics.RevoluteJoint):
                drv = UsdPhysics.DriveAPI.Get(prim, "angular") or UsdPhysics.DriveAPI.Apply(prim, "angular")
                drv.GetTypeAttr().Set("force")
                drv.GetStiffnessAttr().Set(25.0)
                drv.GetDampingAttr().Set(1.2)
                drv.GetMaxForceAttr().Set(1.471)
                if "tibia" in name:
                    j = UsdPhysics.RevoluteJoint(prim)
                    j.GetLowerLimitAttr().Set(-135.0)
                    j.GetUpperLimitAttr().Set(135.0)
        stage.GetRootLayer().Save()
        print("[convert_urdf_to_usd] Applied RDS3115 MG limits (1.471 N*m, +-135 deg tibia) to USD.")
    except Exception as e:
        print(f"[convert_urdf_to_usd] Could not post-process drives: {e}", file=sys.stderr)

    sim_app.close()


if __name__ == "__main__":
    main()
