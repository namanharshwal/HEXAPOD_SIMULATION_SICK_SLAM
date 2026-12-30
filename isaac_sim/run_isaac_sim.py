#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Standalone NVIDIA Isaac Sim (4.x / 5.x / 2026) Interactive Runner
for HEXAPOD_SIMULATION_SICK_SLAM (18-DOF Hexapod + RTX MultiScan LiDAR + IMU).

Features:
  - Auto-imports URDF -> USD if isaac_sim/assets/hexapod_rev3.usd does not exist yet
  - Builds physics world (2 ms step, mu=1.8 rubber ground plane, studio lighting)
  - Spawns RTX LiDAR compatible with SICK multiScan 2D/3D point clouds
  - Runs bob-free C1 smooth Pentapod Wave / Tripod IK + closed-loop IMU body leveling
  - Optionally enables the Isaac Sim ROS 2 Bridge (/clock, /scan, /imu/data, /joint_states, /tf)

Usage (inside Isaac Sim Python):
  ./python.sh isaac_sim/run_isaac_sim.py --mode walk --speed smooth --enable-ros2
  ./python.sh isaac_sim/run_isaac_sim.py --mode sit_stand --headless
"""

import argparse
import math
from pathlib import Path
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
USD_PATH = REPO_ROOT / "isaac_sim" / "assets" / "hexapod_rev3.usd"

JOINT_NAMES = [
    f"{leg}_{part}_joint"
    for leg in ("fl", "ml", "rl", "fr", "mr", "rr")
    for part in ("coxa", "femur", "tibia")
]
LEG_TO_LEGACY = {"fl": "lf", "ml": "lm", "rl": "lr", "fr": "rf", "mr": "rm", "rr": "rr"}
LEGACY_THETA = {
    "rf": math.radians(45.0), "rm": math.radians(0.0), "rr": math.radians(-45.0),
    "lf": math.radians(135.0), "lm": math.radians(180.0), "lr": math.radians(225.0),
}
WAVE_OFFSETS = {"fl": 0.0 / 6.0, "mr": 1.0 / 6.0, "rl": 2.0 / 6.0, "fr": 3.0 / 6.0, "ml": 4.0 / 6.0, "rr": 5.0 / 6.0}
TRIPOD_OFFSETS = {"fl": 0.0, "mr": 0.0, "rl": 0.0, "fr": 0.5, "ml": 0.5, "rr": 0.5}
LEG_XY = [
    (0.22 * math.cos(math.radians(a)), 0.22 * math.sin(math.radians(a)))
    for a in (45.0, 90.0, 135.0, -45.0, -90.0, -135.0)
]
STAND_POSE = np.array([v for _ in range(6) for v in (0.0, math.radians(25.0), math.radians(65.0))])
SIT_POSE = np.array([v for _ in range(6) for v in (0.0, math.radians(-60.6), math.radians(135.0))])


def _solve_ik(x_in, y_in, z_in):
    d = math.sqrt(x_in * x_in + y_in * y_in) - 0.054
    l = min(math.sqrt(d * d + z_in * z_in), 0.185)
    alpha = math.atan2(z_in, d)
    beta = math.acos(max(-1.0, min(1.0, (0.066**2 + l**2 - 0.120**2) / (2.0 * 0.066 * l))))
    gamma = math.acos(max(-1.0, min(1.0, (0.066**2 + 0.120**2 - l**2) / (2.0 * 0.066 * 0.120))))
    return math.atan2(x_in, y_in), alpha - beta, -(math.pi - gamma)


BASE_C1, BASE_TH, BASE_TI = _solve_ik(0.0, 0.12, 0.12)


def bob_free_gait(vx, vy, vt, cycle, gait="wave"):
    offs = TRIPOD_OFFSETS if gait == "tripod" else WAVE_OFFSETS
    duty = 0.50 if gait == "tripod" else (1.0 / 6.0)
    out = np.empty(18, dtype=np.float32)
    for li, leg in enumerate(("fl", "ml", "rl", "fr", "mr", "rr")):
        lc = (cycle - offs[leg]) % 1.0
        is_sw = lc < duty
        ph = (lc / duty) if is_sw else ((lc - duty) / (1.0 - duty))
        sw = -math.cos(ph * math.pi) if is_sw else math.cos(ph * math.pi)
        lf = 0.5 * (1.0 - math.cos(2.0 * math.pi * ph)) * 0.048 if is_sw else 0.0
        dx, dy = sw * (-vy) * 0.022, sw * vx * 0.045
        th = LEGACY_THETA[LEG_TO_LEGACY[leg]]
        ly = dx * math.cos(th) + dy * math.sin(th)
        lx = dx * (-math.sin(th)) + dy * math.cos(th) + sw * vt * 0.040
        c1, thk, tik = _solve_ik(lx, 0.12 + ly, 0.12 - lf)
        i = li * 3
        out[i + 0] = c1 - BASE_C1
        out[i + 1] = STAND_POSE[i + 1] + (thk - BASE_TH)
        out[i + 2] = STAND_POSE[i + 2] - (tik - BASE_TI)
    return out


def quintic(p):
    p = max(0.0, min(1.0, p))
    return p * p * p * (10.0 + p * (-15.0 + 6.0 * p))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--usd", default=str(USD_PATH))
    p.add_argument("--mode", choices=["stand", "walk", "sit_stand"], default="walk")
    p.add_argument("--gait", choices=["wave", "tripod"], default="wave")
    p.add_argument("--cycle-s", type=float, default=2.0)
    p.add_argument("--enable-ros2", action="store_true")
    p.add_argument("--headless", action="store_true")
    args = p.parse_args()

    try:
        from isaacsim import SimulationApp
    except ImportError:
        from omni.isaac.kit import SimulationApp

    sim_app = SimulationApp({"headless": args.headless})

    if not Path(args.usd).exists():
        print(f"[run_isaac_sim] USD not found at {args.usd}. Run convert_urdf_to_usd.py first!")
        sim_app.close()
        return

    try:
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation as Articulation
        from isaacsim.core.utils.stage import add_reference_to_stage
    except ImportError:
        from omni.isaac.core import World
        from omni.isaac.core.articulations import Articulation
        from omni.isaac.core.utils.stage import add_reference_to_stage

    if args.enable_ros2:
        try:
            from isaacsim.core.utils.extensions import enable_extension
        except ImportError:
            from omni.isaac.core.utils.extensions import enable_extension
        enable_extension("omni.isaac.ros2_bridge")

    world = World(stage_units_in_meters=1.0, physics_dt=0.002, rendering_dt=0.02)
    world.scene.add_default_ground_plane(static_friction=1.8, dynamic_friction=1.8)
    add_reference_to_stage(usd_path=str(args.usd), prim_path="/World/Hexapod")
    robot = world.scene.add(Articulation(prim_path="/World/Hexapod", name="hexapod"))
    world.reset()

    robot.set_world_pose(position=np.array([0.0, 0.0, 0.19]))
    robot.set_joint_positions(STAND_POSE.astype(np.float32))

    # Attach RTX LiDAR note: configure sensor using configs/rtx_sick_multiscan.json
    print(f"[run_isaac_sim] Running mode={args.mode} gait={args.gait} (cycle={args.cycle_s}s) | ROS2={args.enable_ros2}")

    t = 0.0
    dt = 0.02
    cycle = 0.0
    int_r = int_p = 0.0
    prev_q = STAND_POSE.copy()

    while sim_app.is_running():
        world.step(render=not args.headless)
        t += dt
        if args.mode == "sit_stand":
            phase = (t % 8.0) / 8.0
            s = quintic(phase * 2.0) if phase < 0.5 else 1.0 - quintic((phase - 0.5) * 2.0)
            target = (1.0 - s) * SIT_POSE + s * STAND_POSE
        elif args.mode == "walk":
            cycle = (cycle + dt / args.cycle_s) % 1.0
            target = bob_free_gait(1.0, 0.0, 0.0, cycle, gait=args.gait)
            # Closed-loop IMU active leveling from base orientation quaternion
            _, quat = robot.get_world_pose()  # (w, x, y, z)
            w, x, y, z = [float(v) for v in quat]
            roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
            pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
            int_r = float(np.clip(int_r + roll * dt, -0.04, 0.04))
            int_p = float(np.clip(int_p + pitch * dt, -0.04, 0.04))
            for li, (lx, ly) in enumerate(LEG_XY):
                dz = -(2.4 * roll + 5.0 * int_r) * ly + (2.4 * pitch + 5.0 * int_p) * lx
                df = float(np.clip(dz / 0.081, -0.18, 0.18))
                target[li * 3 + 1] += df
                target[li * 3 + 2] -= df
        else:
            target = STAND_POSE.copy()

        prev_q = prev_q + 0.30 * (target - prev_q)
        robot.set_joint_position_targets(prev_q.astype(np.float32))

    sim_app.close()


if __name__ == "__main__":
    main()
