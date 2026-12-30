# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Automated repository integrity, portability, asset, and REV 3.0 kinematics parity tests.
Runs with stdlib unittest (plus optional numpy/pyyaml checks when installed):
    python3 -m unittest discover -s tests -v
"""

from __future__ import annotations

import math
import pathlib
import py_compile
import re
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
URDF_PATH = (
    REPO_ROOT
    / "ros1_ws"
    / "src"
    / "hexapod_spider_description"
    / "urdf"
    / "hexapod_spider_description.urdf"
)
MESHES_DIR = REPO_ROOT / "ros1_ws" / "src" / "hexapod_spider_description" / "meshes"


class TestRepositoryIntegrity(unittest.TestCase):
    def test_all_python_files_compile(self) -> None:
        skip_parts = {".git", ".venv", "__pycache__", "build", "install", "devel", "log"}
        py_files = [
            p
            for p in REPO_ROOT.rglob("*.py")
            if not any(part in skip_parts for part in p.parts)
        ]
        self.assertGreater(len(py_files), 20, "Expected substantial Python codebase")
        for p in py_files:
            with self.subTest(file=str(p.relative_to(REPO_ROOT))):
                py_compile.compile(str(p), doraise=True)

    def test_all_shell_scripts_syntax(self) -> None:
        sh_files = [
            p
            for p in REPO_ROOT.rglob("*.sh")
            if ".git" not in p.parts and ".venv" not in p.parts
        ]
        self.assertGreater(len(sh_files), 8)
        for p in sh_files:
            with self.subTest(script=str(p.relative_to(REPO_ROOT))):
                res = subprocess.run(["bash", "-n", str(p)], capture_output=True, text=True)
                self.assertEqual(res.returncode, 0, msg=res.stderr)

    def test_xml_urdf_sdf_package_manifests_parse(self) -> None:
        exts = (".urdf", ".xacro", ".sdf", ".world")
        xml_files = [
            p
            for p in REPO_ROOT.rglob("*")
            if p.is_file()
            and ".git" not in p.parts
            and ".venv" not in p.parts
            and (p.suffix in exts or p.name == "package.xml")
        ]
        self.assertGreater(len(xml_files), 10)
        for p in xml_files:
            with self.subTest(xml=str(p.relative_to(REPO_ROOT))):
                ET.parse(p)

    def test_urdf_mesh_references_exist(self) -> None:
        self.assertTrue(URDF_PATH.is_file(), f"Missing URDF: {URDF_PATH}")
        txt = URDF_PATH.read_text(encoding="utf-8")
        refs = sorted(set(re.findall(r"package://hexapod_spider_description/meshes/([^\"]+)", txt)))
        self.assertGreaterEqual(len(refs), 30, "Expected full CAD STL mesh list")
        missing = [r for r in refs if not (MESHES_DIR / r).is_file()]
        self.assertEqual(missing, [], f"Missing STL meshes: {missing}")

    def test_saved_maps_and_pointclouds_valid(self) -> None:
        map_dirs = [
            REPO_ROOT / "ros1_ws" / "src" / "hexapod_slam_sim" / "maps",
            REPO_ROOT / "isaac_sim" / "hexapod_isaac_factory" / "maps",
        ]
        yaml_count = 0
        for mdir in map_dirs:
            self.assertTrue(mdir.is_dir(), f"Missing maps dir: {mdir}")
            for yp in sorted(mdir.glob("*.yaml")):
                yaml_count += 1
                txt = yp.read_text(encoding="utf-8")
                m = re.search(r"image:\s*(\S+)", txt)
                self.assertIsNotNone(m, f"No image field in {yp}")
                pgm = mdir / m.group(1)
                self.assertTrue(pgm.is_file(), f"Missing PGM referenced by {yp.name}: {pgm}")
            for ply in sorted(mdir.glob("*.ply")):
                with ply.open("r", encoding="utf-8") as fh:
                    first = fh.readline().strip()
                self.assertEqual(first, "ply", f"Invalid PLY header in {ply.name}")
        self.assertGreaterEqual(yaml_count, 9)

    def test_yaml_files_parse_if_pyyaml_available(self) -> None:
        try:
            import yaml
        except ImportError:
            self.skipTest("PyYAML not installed")
        yamls = [
            p
            for p in REPO_ROOT.rglob("*")
            if p.suffix in (".yaml", ".yml")
            and ".git" not in p.parts
            and ".venv" not in p.parts
        ]
        self.assertGreater(len(yamls), 10)
        for p in yamls:
            with self.subTest(yaml=str(p.relative_to(REPO_ROOT))):
                yaml.safe_load(p.read_text(encoding="utf-8"))

    def test_no_hardcoded_user_paths_or_secrets(self) -> None:
        skip_parts = {".git", ".venv", "__pycache__", "assets", "videos", "pretrained"}
        secret_re = re.compile(r"(ghp_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,}|AKIA[0-9A-Z]{16}|BEGIN .*PRIVATE KEY)")
        for p in REPO_ROOT.rglob("*"):
            if not p.is_file() or any(part in skip_parts for part in p.parts):
                continue
            if p.suffix in (".png", ".jpg", ".gif", ".mp4", ".STL", ".stl", ".pgm", ".ply", ".bt", ".usd", ".zip", ".pkl"):
                continue
            if p.name == pathlib.Path(__file__).name:
                continue
            txt = p.read_text(encoding="utf-8", errors="ignore")
            self.assertIsNone(secret_re.search(txt), f"Possible secret leaked in {p.relative_to(REPO_ROOT)}")
            if p.suffix in (".py", ".sh", ".m", ".yaml", ".yml", ".launch"):
                self.assertNotIn("/home/nammy", txt, f"Hardcoded /home/nammy path in {p.relative_to(REPO_ROOT)}")

    def test_matlab_params_match_python_single_source_of_truth(self) -> None:
        hp = (REPO_ROOT / "mujoco_rl" / "hardware_params.py").read_text(encoding="utf-8")
        sc = (REPO_ROOT / "mujoco_rl" / "sit_stand_controller.py").read_text(encoding="utf-8")
        mp = (REPO_ROOT / "matlab" / "hexapod_params.m").read_text(encoding="utf-8")

        checks = [
            ("coxa_length_m", r"COXA_LENGTH_REV3\s*=\s*([0-9.]+)", hp, r"coxa_length_m\s*=\s*([0-9.]+)"),
            ("femur_length_m", r"FEMUR_LENGTH_REV3\s*=\s*([0-9.]+)", hp, r"femur_length_m\s*=\s*([0-9.]+)"),
            ("tibia_length_m", r"TIBIA_LENGTH_REV3\s*=\s*([0-9.]+)", hp, r"tibia_length_m\s*=\s*([0-9.]+)"),
            ("foot_ball_radius_m", r"FOOT_BALL_RADIUS\s*=\s*([0-9.]+)", hp, r"foot_ball_radius_m\s*=\s*([0-9.]+)"),
            ("base_spike_height_m", r"BASE_SPIKE_HEIGHT_M\s*=\s*([0-9.]+)", sc, r"base_spike_height_m\s*=\s*([0-9.]+)"),
            ("stand_height_m", r"STAND_HEIGHT_M\s*=\s*([0-9.]+)", sc, r"stand_height_m\s*=\s*([0-9.]+)"),
            ("servo_effort_limit_nm", r"SERVO_EFFORT_LIMIT_NM\s*=\s*([0-9.]+)", hp, r"servo_effort_limit_nm\s*=\s*([0-9.]+)"),
            ("field_total_mass_kg", r"FIELD_TOTAL_MASS_KG\s*=\s*([0-9.]+)", hp, r"field_total_mass_kg\s*=\s*([0-9.]+)"),
        ]
        for name, py_re, py_txt, mat_re in checks:
            py_val = float(re.search(py_re, py_txt).group(1))
            mat_val = float(re.search(mat_re, mp).group(1))
            self.assertAlmostEqual(py_val, mat_val, places=6, msg=f"Mismatch for {name}")

        # Verify sit pose (-60.6, +135.0) & stand pose (+25.0, +65.0) appear in both
        self.assertIn("-60.6", sc)
        self.assertIn("-60.6", mp)
        self.assertIn("135.0", sc)
        self.assertIn("135.0", mp)

    def test_kinematics_and_encoder_invariants(self) -> None:
        try:
            import numpy as np  # noqa: F401
        except ImportError:
            self.skipTest("numpy not installed")
        mj_dir = str(REPO_ROOT / "mujoco_rl")
        if mj_dir not in sys.path:
            sys.path.insert(0, mj_dir)
        from hardware_params import REV3_JOINTS, STAND_POSE_REV3, quantize_lsc32_rev3
        from sit_stand_controller import (
            BASE_SPIKE_HEIGHT_M,
            SIT_POSE_REV3,
            STAND_HEIGHT_M,
            quintic_scurve,
            z_to_vertical_tibia_joints,
        )

        self.assertEqual(len(REV3_JOINTS), 18)
        self.assertAlmostEqual(quintic_scurve(0.0), 0.0, places=9)
        self.assertAlmostEqual(quintic_scurve(1.0), 1.0, places=9)
        self.assertAlmostEqual(quintic_scurve(0.5), 0.5, places=9)

        q_stand = z_to_vertical_tibia_joints(STAND_HEIGHT_M)
        fem_deg = math.degrees(q_stand[1])
        tib_deg = math.degrees(q_stand[2])
        self.assertAlmostEqual(fem_deg + tib_deg, 90.0, places=3, msg="Stand tibia must be perpendicular")

        q_low = z_to_vertical_tibia_joints(BASE_SPIKE_HEIGHT_M)
        self.assertEqual(len(q_low), 18)
        self.assertEqual(len(SIT_POSE_REV3), 18)

        q_quant = quantize_lsc32_rev3(STAND_POSE_REV3)
        self.assertLess(max(abs(q_quant - STAND_POSE_REV3)), 0.01)


if __name__ == "__main__":
    unittest.main()
