#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Convert a real ROS occupancy grid map (.pgm + .yaml) into fast, merged
Gazebo Classic (.world, SDF 1.6) and Modern Gazebo (.sdf, SDF 1.8) 3D arenas!

Horizontal run-length merging collapses ~6,700 pixels into ~600 clean walls so
Gazebo loads in < 1 second with exact 1:1 alignment to /map and OctoMap .bt!
"""

import argparse
import os
import sys
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from octomap_bt_decoder import load_pgm


def extract_wall_boxes(pgm_path: str, yaml_path: str, wall_height: float = 1.6, occ_thresh: int = 120):
    meta = yaml.safe_load(open(yaml_path, "r"))
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    img = load_pgm(pgm_path)
    H, W = img.shape
    occ = img < occ_thresh
    # Step 1: Greedy 2D rectangle merging (dramatically cuts ODE box count for fast Gazebo & LiDAR!)
    used = np.zeros_like(occ, dtype=bool)
    boxes = []
    for r in range(H):
        c = 0
        while c < W:
            if not occ[r, c] or used[r, c]:
                c += 1
                continue
            # Expand right
            c2 = c
            while c2 < W and occ[r, c2] and not used[r, c2]:
                c2 += 1
            # Expand down while entire horizontal span is occupied & unused
            r2 = r + 1
            while r2 < H and np.all(occ[r2, c:c2]) and not np.any(used[r2, c:c2]):
                r2 += 1
            used[r:r2, c:c2] = True
            sx = (c2 - c) * res
            sy = (r2 - r) * res
            wx = ox + (c + c2) * 0.5 * res
            wy = oy + (H - 0.5 * (r + r2)) * res
            boxes.append((wx, wy, wall_height * 0.5, sx, sy, wall_height))
            c = c2
    return boxes, (ox, oy, W * res, H * res)


def write_gazebo_classic(boxes, bounds, out_path: str, world_name: str):
    ox, oy, w, h = bounds
    cx, cy = ox + 0.5 * w, oy + 0.5 * h
    cam_x, cam_y, cam_z = cx + 0.35 * w, cy - 0.42 * h, 9.8
    lines = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.6">',
        f'  <world name="{world_name}">',
        '    <physics type="ode"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>500</real_time_update_rate></physics>',
        '    <gui fullscreen="0">',
        '      <camera name="user_camera">',
        f'        <pose>{cam_x:.2f} {cam_y:.2f} {cam_z:.2f} 0 0.64 2.22</pose>',
        '        <view_controller>orbit</view_controller>',
        '      </camera>',
        '    </gui>',
        '    <include><uri>model://sun</uri></include>',
        '    <include><uri>model://ground_plane</uri></include>',
        '    <model name="real_map_walls"><static>true</static><link name="walls">',
    ]
    for i, (x, y, z, sx, sy, sz) in enumerate(boxes):
        lines.append(
            f'      <collision name="c{i}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>'
        )
        lines.append(
            f'      <visual name="v{i}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
            f'<material><ambient>0.36 0.44 0.54 1</ambient><diffuse>0.55 0.65 0.78 1</diffuse></material></visual>'
        )
    lines += ['    </link></model>', '  </world>', '</sdf>']
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as f:
        f.write("\n".join(lines) + "\n")


def write_gazebo_modern(boxes, out_path: str, world_name: str):
    lines = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.8">',
        f'  <world name="{world_name}">',
        '    <physics name="2ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>',
        '    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>',
        '    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>5 5 18 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><direction>-0.3 0.2 -0.9</direction></light>',
        '    <model name="ground_plane"><static>true</static><link name="link"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry><surface><friction><ode><mu>1.8</mu><mu2>1.8</mu2></ode></friction></surface></collision><visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry><material><ambient>0.24 0.26 0.30 1</ambient><diffuse>0.24 0.26 0.30 1</diffuse></material></visual></link></model>',
        '    <model name="real_map_walls"><static>true</static><link name="walls">',
    ]
    for i, (x, y, z, sx, sy, sz) in enumerate(boxes):
        lines.append(
            f'      <collision name="c{i}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>'
        )
        lines.append(
            f'      <visual name="v{i}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
            f'<material><ambient>0.36 0.44 0.54 1</ambient><diffuse>0.55 0.65 0.78 1</diffuse></material></visual>'
        )
    lines += ['    </link></model>', '  </world>', '</sdf>']
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as f:
        f.write("\n".join(lines) + "\n")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--map-yaml", required=True)
    p.add_argument("--out-world", required=True)
    p.add_argument("--out-sdf", default=None)
    p.add_argument("--wall-height", type=float, default=1.6)
    args = p.parse_args()

    meta = yaml.safe_load(open(args.map_yaml))
    pgm_path = os.path.join(os.path.dirname(args.map_yaml), meta["image"])
    wname = os.path.splitext(os.path.basename(args.map_yaml))[0]
    boxes, bounds = extract_wall_boxes(pgm_path, args.map_yaml, wall_height=args.wall_height)
    write_gazebo_classic(boxes, bounds, args.out_world, wname)
    if args.out_sdf:
        write_gazebo_modern(boxes, args.out_sdf, wname)
    print(f"[gen_world] {wname}: {len(boxes)} merged wall segments (bounds={tuple(round(v,2) for v in bounds)}) -> {args.out_world}")


if __name__ == "__main__":
    main()
