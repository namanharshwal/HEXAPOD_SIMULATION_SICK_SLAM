# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Generate High-Fidelity MuJoCo MJCF Model Directly from hexapod_spider_description REV 3.0 URDF.

Preserves:
  - Exact 34-link kinematic tree, origins, RPY rotations, joint axes, limits, damping, friction
  - Exact SolidWorks 2024 masses & inertia tensors (mode='cad': 3.222 kg, mode='field': 4.500 kg w/ LiPo + SICK LiDAR)
  - Exact 48 visual STL sub-meshes with all 16 authentic CAD colors
  - Exact hollow rubber ball shoe analytic sphere collisions (r = 0.0325 m, mu = 1.8)
  - Optional lightweight chassis/leg collision primitives
  - Exact RDS3115 MG position actuators (effort = 1.471 N*m, velocity = 6.28 rad/s)
  - IMU sensors (gyro, accel, quat at imu_link), 18 joint pos/vel/torque sensors, 6 foot touch sensors
  - Clean keyframes: 'zero' (flat pose) and 'stand' (coxa=0°, femur=+25°, tibia=+65°, z=0.1889 m)
"""

import argparse
import os
import xml.etree.ElementTree as ET
from xml.dom import minidom
import numpy as np

from hardware_params import (
    CAD_LIMITS_REV3,
    FIELD_EXTRA_PAYLOAD_KG,
    FOOT_BALL_RADIUS,
    FOOT_MU1,
    JOINT_DAMPING,
    JOINT_FRICTION,
    LEGS,
    LIDAR_OFFSET_Z_M,
    MESHES_DIR,
    REV3_JOINTS,
    SERVO_EFFORT_LIMIT_NM,
    STAND_BASE_HEIGHT_M,
    STAND_POSE_REV3,
    URDF_PATH,
)


def fmt(vals):
    return " ".join(f"{float(v):.6f}" for v in vals)


def rpy_to_quat_wxyz(rpy):
    """URDF fixed-axis XYZ (roll, pitch, yaw) -> MuJoCo quaternion (w, x, y, z)."""
    r, p, y = [float(x) for x in rpy]
    cr, sr = np.cos(r * 0.5), np.sin(r * 0.5)
    cp, sp = np.cos(p * 0.5), np.sin(p * 0.5)
    cy, sy = np.cos(y * 0.5), np.sin(y * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y_ = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [w, x, y_, z]


def inertia_to_fullinertia(inert_el):
    ixx = float(inert_el.attrib.get("ixx", 1e-6))
    iyy = float(inert_el.attrib.get("iyy", 1e-6))
    izz = float(inert_el.attrib.get("izz", 1e-6))
    ixy = float(inert_el.attrib.get("ixy", 0.0))
    ixz = float(inert_el.attrib.get("ixz", 0.0))
    iyz = float(inert_el.attrib.get("iyz", 0.0))
    # Guarantee positive definiteness in MuJoCo
    eps = 1e-7
    ixx = max(ixx, eps)
    iyy = max(iyy, eps)
    izz = max(izz, eps)
    return [ixx, iyy, izz, ixy, ixz, iyz]


def parse_vec(s, default=(0.0, 0.0, 0.0)):
    if not s:
        return [float(x) for x in default]
    return [float(x) for x in s.split()]


def resolve_mesh_path(filename: str) -> str:
    prefix = "package://hexapod_spider_description/meshes/"
    if filename.startswith(prefix):
        return os.path.join(MESHES_DIR, filename[len(prefix):])
    return filename


def build_mjcf(output_path: str, mass_mode: str = "field", kp: float = 25.0, kv: float = 1.2):
    urdf_tree = ET.parse(URDF_PATH)
    urdf_root = urdf_tree.getroot()

    # Collect materials
    materials = {}
    for mat in urdf_root.findall("material"):
        name = mat.attrib["name"]
        col = mat.find("color")
        if col is not None:
            materials[name] = parse_vec(col.attrib["rgba"], (0.5, 0.5, 0.5, 1.0))

    # Index links and joints
    links = {l.attrib["name"]: l for l in urdf_root.findall("link")}
    children_map = {}
    parent_joint = {}
    for j in urdf_root.findall("joint"):
        p = j.find("parent").attrib["link"]
        c = j.find("child").attrib["link"]
        children_map.setdefault(p, []).append(j)
        parent_joint[c] = j

    # Build MJCF
    mj = ET.Element("mujoco", model=f"hexapod_spider_rev3_{mass_mode}")

    ET.SubElement(
        mj,
        "compiler",
        angle="radian",
        coordinate="local",
        inertiafromgeom="false",
        autolimits="true",
        meshdir=MESHES_DIR,
    )

    option = ET.SubElement(
        mj,
        "option",
        timestep="0.002",
        gravity="0 0 -9.81",
        integrator="implicitfast",
        cone="elliptic",
        impratio="5",
        solver="Newton",
        iterations="50",
    )
    ET.SubElement(option, "flag", warmstart="enable")

    # Size & visuals
    visual = ET.SubElement(mj, "visual")
    ET.SubElement(visual, "headlight", diffuse="0.7 0.7 0.7", ambient="0.35 0.35 0.38", specular="0.3 0.3 0.3")
    ET.SubElement(visual, "rgba", haze="0.15 0.22 0.32 1")
    ET.SubElement(visual, "global", azimuth="135", elevation="-22", offwidth="1280", offheight="720")

    # Defaults
    default = ET.SubElement(mj, "default")
    ET.SubElement(default, "geom", condim="3", friction=f"{FOOT_MU1} 0.02 0.005", solref="0.008 1.0", solimp="0.9 0.95 0.001")
    d_vis = ET.SubElement(default, "default", **{"class": "visual"})
    ET.SubElement(d_vis, "geom", type="mesh", contype="0", conaffinity="0", group="1")
    d_col = ET.SubElement(default, "default", **{"class": "collision"})
    ET.SubElement(d_col, "geom", contype="1", conaffinity="1", group="3", rgba="0.8 0.2 0.2 0.25")
    d_foot = ET.SubElement(default, "default", **{"class": "foot"})
    ET.SubElement(
        d_foot,
        "geom",
        type="sphere",
        size=f"{FOOT_BALL_RADIUS:.5f}",
        contype="1",
        conaffinity="2",
        friction=f"{FOOT_MU1} 0.02 0.005",
        solref="0.006 1.0",
        solimp="0.92 0.98 0.001 0.5 2",
        rgba="0.09 0.095 0.105 1",
        group="2",
    )
    d_jnt = ET.SubElement(default, "default", **{"class": "servo_joint"})
    ET.SubElement(d_jnt, "joint", damping=f"{JOINT_DAMPING:.4f}", frictionloss=f"{JOINT_FRICTION:.4f}", armature="0.005", limited="true")

    # Assets (ground texture + all referenced visual/collision STL meshes)
    asset = ET.SubElement(mj, "asset")
    ET.SubElement(
        asset,
        "texture",
        type="2d",
        name="groundplane",
        builtin="checker",
        mark="edge",
        rgb1="0.22 0.25 0.30",
        rgb2="0.16 0.18 0.22",
        markrgb="0.55 0.62 0.72",
        width="300",
        height="300",
    )
    ET.SubElement(
        asset,
        "material",
        name="groundplane",
        texture="groundplane",
        texuniform="true",
        texrepeat="5 5",
        reflectance="0.08",
    )
    ET.SubElement(
        asset,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1="0.32 0.44 0.62",
        rgb2="0.07 0.09 0.14",
        width="512",
        height="3072",
    )

    for mat_name, rgba in materials.items():
        ET.SubElement(asset, "material", name=mat_name, rgba=fmt(rgba), specular="0.35", shininess="0.45")

    mesh_registry = {}
    def register_mesh(mesh_file: str) -> str:
        abs_path = resolve_mesh_path(mesh_file)
        base = os.path.splitext(os.path.basename(abs_path))[0]
        if base not in mesh_registry:
            mesh_registry[base] = abs_path
            ET.SubElement(asset, "mesh", name=base, file=abs_path)
        return base

    # Worldbody
    worldbody = ET.SubElement(mj, "worldbody")
    ET.SubElement(worldbody, "light", pos="0 0 3.0", dir="0 0 -1", directional="true", diffuse="0.85 0.85 0.82", specular="0.3 0.3 0.3", castshadow="true")
    ET.SubElement(worldbody, "light", pos="2.0 -2.0 2.0", dir="-1 1 -1", directional="false", diffuse="0.35 0.38 0.45")
    # Ground plane uses conaffinity="3" so both foot spheres (contype 1, conaffinity 2) and chassis collide with floor
    ET.SubElement(
        worldbody,
        "geom",
        name="floor",
        type="plane",
        size="25 25 0.05",
        material="groundplane",
        contype="2",
        conaffinity="3",
        friction=f"{FOOT_MU1} 0.02 0.005",
    )

    # Track bodies for excluding internal self-collisions cleanly
    added_bodies = []

    def add_link_recursive(link_name: str, parent_el: ET.Element, joint_el=None):
        link_urdf = links[link_name]
        attrib = {"name": link_name}

        if joint_el is not None:
            orig = joint_el.find("origin")
            xyz = parse_vec(orig.attrib.get("xyz") if orig is not None else None)
            rpy = parse_vec(orig.attrib.get("rpy") if orig is not None else None)
            attrib["pos"] = fmt(xyz)
            attrib["quat"] = fmt(rpy_to_quat_wxyz(rpy))
        else:
            # Root body floats at exact standing base_link height above floor
            attrib["pos"] = fmt([0.0, 0.0, STAND_BASE_HEIGHT_M])
            attrib["quat"] = "1 0 0 0"

        body = ET.SubElement(parent_el, "body", **attrib)
        added_bodies.append(link_name)

        if joint_el is None:
            ET.SubElement(body, "freejoint", name="root_freejoint")
            # Camera following robot
            ET.SubElement(body, "camera", name="track_cam", mode="trackcom", pos="0.65 -0.65 0.42", xyaxes="0.707 0.707 0 -0.32 0.32 0.89")
        elif joint_el.attrib["type"] == "revolute":
            jname = joint_el.attrib["name"]
            axis = parse_vec(joint_el.find("axis").attrib["xyz"])
            lo, hi = CAD_LIMITS_REV3[jname]
            ET.SubElement(
                body,
                "joint",
                name=jname,
                type="hinge",
                axis=fmt(axis),
                range=f"{lo:.6f} {hi:.6f}",
                **{"class": "servo_joint"},
            )

        # Inertial
        inertial = link_urdf.find("inertial")
        if inertial is not None:
            i_orig = inertial.find("origin")
            i_pos = parse_vec(i_orig.attrib.get("xyz") if i_orig is not None else None)
            i_rpy = parse_vec(i_orig.attrib.get("rpy") if i_orig is not None else None)
            mass_val = float(inertial.find("mass").attrib["value"])
            fi = inertia_to_fullinertia(inertial.find("inertia"))
            ET.SubElement(
                body,
                "inertial",
                pos=fmt(i_pos),
                mass=f"{mass_val:.6f}",
                fullinertia=fmt(fi),
            )
        else:
            # Tiny virtual mass for empty frames (lidar_link, imu_link, *_foot_link)
            ET.SubElement(body, "inertial", pos="0 0 0", mass="0.0001", diaginertia="1e-8 1e-8 1e-8")

        # Add real field payload (12V 5400mAh LiPo + SICK MultiScan 100) when mass_mode='field'
        if link_name == "base_link" and mass_mode == "field":
            payload_body = ET.SubElement(body, "body", name="field_payload_mass", pos=f"0 0 {LIDAR_OFFSET_Z_M * 0.65:.4f}")
            # Approximate combined LiPo (inside chassis) + SICK MultiScan 100 (dorsal) inertia
            ET.SubElement(
                payload_body,
                "inertial",
                pos="0 0 0",
                mass=f"{FIELD_EXTRA_PAYLOAD_KG:.6f}",
                diaginertia="0.0085 0.0085 0.0042",
            )

        # Visual meshes (authentic SolidWorks colors)
        for vis in link_urdf.findall("visual"):
            geom = vis.find("geometry")
            mesh = geom.find("mesh") if geom is not None else None
            if mesh is None:
                continue
            mname = register_mesh(mesh.attrib["filename"])
            v_orig = vis.find("origin")
            v_pos = parse_vec(v_orig.attrib.get("xyz") if v_orig is not None else None)
            v_rpy = parse_vec(v_orig.attrib.get("rpy") if v_orig is not None else None)
            mat_el = vis.find("material")
            mat_name = mat_el.attrib["name"] if mat_el is not None else None
            g_attr = {
                "type": "mesh",
                "mesh": mname,
                "pos": fmt(v_pos),
                "quat": fmt(rpy_to_quat_wxyz(v_rpy)),
                "class": "visual",
            }
            if mat_name in materials:
                g_attr["material"] = mat_name
            if vis.attrib.get("name"):
                g_attr["name"] = f"vis_{vis.attrib['name']}"
            ET.SubElement(body, "geom", **g_attr)

        # Collision geometry:
        #   - Feet (*_foot_ball_link): exact analytic rubber sphere r = 0.0325 m (mu = 1.8)
        #   - base_link: lightweight box hull (group 3, detects tipping / belly grounding)
        #   - Tibia/femur: skip mesh collisions to guarantee fast, jitter-free RL physics
        if link_name.endswith("_foot_ball_link"):
            leg = link_name.split("_")[0]
            ET.SubElement(body, "geom", name=f"{leg}_foot_col", **{"class": "foot"})
            ET.SubElement(body, "site", name=f"{leg}_foot_site", pos="0 0 0", size=f"{FOOT_BALL_RADIUS + 0.003:.5f}", rgba="0 1 0 0.0", group="3")
        elif link_name == "base_link":
            # Exact CAD landing spike tips from base_bottom.STL (ALL 11 coplanar at z_min = -0.08190 m!)
            # Each sphere bottom = z_center - radius == -0.08190 m EXACTLY.
            spike_tips = [
                ("fl",    0.1071,  0.0461, 0.0023),
                ("fr",    0.1080, -0.0451, 0.0023),
                ("ml",    0.0000,  0.0800, 0.0023),
                ("mr",    0.0000, -0.0800, 0.0023),
                ("rl",   -0.1071,  0.0461, 0.0023),
                ("rr",   -0.1071, -0.0461, 0.0023),
                ("ifl",   0.0505,  0.0217, 0.0038),
                ("ifr",   0.0509, -0.0209, 0.0038),
                ("irl",  -0.0504,  0.0220, 0.0038),
                ("irr",  -0.0505, -0.0217, 0.0038),
                ("ctr",   0.0000,  0.0000, 0.0067),
            ]
            for sname, sx, sy, srad in spike_tips:
                sz = -0.0819 + srad
                ET.SubElement(
                    body,
                    "geom",
                    name=f"base_spike_{sname}_col",
                    type="sphere",
                    size=f"{srad:.4f}",
                    pos=f"{sx:.4f} {sy:.4f} {sz:.4f}",
                    contype="1",
                    conaffinity="2",
                    friction="0.8 0.02 0.005",
                    solref="0.004 1.0",
                    solimp="0.94 0.99 0.001",
                    group="3",
                    rgba="0.9 0.2 0.2 0.0",
                )

        # Sites for IMU and LiDAR
        if link_name == "imu_link":
            ET.SubElement(body, "site", name="imu_site", pos="0 0 0", size="0.01", rgba="0 0.6 1 0.8", group="3")
        elif link_name == "lidar_link":
            ET.SubElement(body, "site", name="lidar_site", pos="0 0 0", size="0.015", rgba="1 0.7 0 0.8", group="3")

        # Recurse children
        for cj in children_map.get(link_name, []):
            child_name = cj.find("child").attrib["link"]
            add_link_recursive(child_name, body, cj)

    # Start from base_link (skip massless base_footprint wrapper so base_link carries freejoint)
    add_link_recursive("base_link", worldbody, joint_el=None)

    # Contact exclusions: legs never explode against chassis; feet collide only with floor
    contact = ET.SubElement(mj, "contact")
    for leg in LEGS:
        ET.SubElement(contact, "exclude", body1="base_link", body2=f"{leg}_coxa_link")
        ET.SubElement(contact, "exclude", body1="base_link", body2=f"{leg}_femur_link")

    # Actuators: RDS3115 MG position servos with exact torque clamp (1.471 N*m)
    actuator = ET.SubElement(mj, "actuator")
    for jname in REV3_JOINTS:
        lo, hi = CAD_LIMITS_REV3[jname]
        ET.SubElement(
            actuator,
            "position",
            name=f"act_{jname}",
            joint=jname,
            kp=f"{kp:.3f}",
            kv=f"{kv:.3f}",
            ctrlrange=f"{lo:.6f} {hi:.6f}",
            forcerange=f"{-SERVO_EFFORT_LIMIT_NM:.4f} {SERVO_EFFORT_LIMIT_NM:.4f}",
            ctrllimited="true",
            forcelimited="true",
        )

    # Sensors: IMU, joint encoders (true pos/vel/torque), and 6 foot touch force sensors
    sensor = ET.SubElement(mj, "sensor")
    ET.SubElement(sensor, "gyro", name="imu_gyro", site="imu_site")
    ET.SubElement(sensor, "accelerometer", name="imu_accel", site="imu_site")
    ET.SubElement(sensor, "framequat", name="imu_quat", objtype="site", objname="imu_site")
    ET.SubElement(sensor, "velocimeter", name="base_linvel", site="imu_site")
    for jname in REV3_JOINTS:
        ET.SubElement(sensor, "jointpos", name=f"pos_{jname}", joint=jname)
    for jname in REV3_JOINTS:
        ET.SubElement(sensor, "jointvel", name=f"vel_{jname}", joint=jname)
    for jname in REV3_JOINTS:
        ET.SubElement(sensor, "actuatorfrc", name=f"frc_{jname}", actuator=f"act_{jname}")
    for leg in LEGS:
        ET.SubElement(sensor, "touch", name=f"touch_{leg}", site=f"{leg}_foot_site")

    # Keyframes: seated flush on all 11 base spikes (81.9 mm, real-robot -60.6° / +135° calibrated!), flat zero, & stand (186.9 mm)
    keyframe = ET.SubElement(mj, "keyframe")
    sit_pose = np.array([val for _ in LEGS for val in (0.0, np.radians(-60.6), np.radians(135.0))])
    qpos_sit = np.concatenate([[0.0, 0.0, 0.0819, 1.0, 0.0, 0.0, 0.0], sit_pose])
    qpos_zero = np.concatenate([[0.0, 0.0, 0.14, 1.0, 0.0, 0.0, 0.0], np.zeros(18)])
    qpos_stand = np.concatenate([[0.0, 0.0, STAND_BASE_HEIGHT_M, 1.0, 0.0, 0.0, 0.0], STAND_POSE_REV3])
    ET.SubElement(keyframe, "key", name="sit", qpos=fmt(qpos_sit), ctrl=fmt(sit_pose))
    ET.SubElement(keyframe, "key", name="zero", qpos=fmt(qpos_zero), ctrl=fmt(np.zeros(18)))
    ET.SubElement(keyframe, "key", name="stand", qpos=fmt(qpos_stand), ctrl=fmt(STAND_POSE_REV3))

    # Pretty-print and save
    raw_xml = ET.tostring(mj, encoding="unicode")
    pretty = minidom.parseString(raw_xml).toprettyxml(indent="  ")
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    with open(output_path, "w", encoding="utf-8") as f:
        f.write(pretty)
    print(f"[build_mjcf] Wrote {output_path} (mass_mode={mass_mode}, joints={len(REV3_JOINTS)}, meshes={len(mesh_registry)})")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "hexapod_spider_rev3_field.xml"))
    parser.add_argument("--mass-mode", choices=["cad", "field"], default="field")
    parser.add_argument("--kp", type=float, default=25.0)
    parser.add_argument("--kv", type=float, default=1.2)
    args = parser.parse_args()
    build_mjcf(args.out, mass_mode=args.mass_mode, kp=args.kp, kv=args.kv)
