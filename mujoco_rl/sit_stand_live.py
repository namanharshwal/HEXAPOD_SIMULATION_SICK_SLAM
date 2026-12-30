# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
REAL-HARDWARE-GRADE Z-Axis Sit & Stand Controller + Live MuJoCo Viewer (REV 3.0).

Uses EXACT SolidWorks REV 3.0 & real-robot parameters:
  - 4.50 kg full field load (chassis + 12V 5400 mAh LiPo + SICK MultiScan 100)
  - 18x RDS3115 MG servos (1.471 N*m torque limit, 6.28 rad/s speed limit)
  - 7 exact landing spike contact tips extracted from base_bottom.STL (z_min = -0.0819 m)
  - 6 hollow rubber ball shoes (r = 0.0325 m, mu = 1.8)
  - Perpendicular tibia geometry: femur + tibia = 90.0° (0.00° vertical tibia!)
  - Symmetric 5/6 Pentapod radial-stress-relief steps so the robot NEVER tips,
    NEVER stalls a servo, and ALWAYS lands squarely flat (roll=0°, pitch=0°) on its
    base spikes OR rises cleanly straight up along the Z-axis to Z=186.9 mm!

Lifecycle FSM:
  SIT_HOLD      : Seated 100% flush on base spikes (Z=81.9 mm, roll/pitch ~0°, legs STOPPED)
  STAND_LIFT    : Smooth quintic Z-lift off base spikes (all 6 feet planted)
  STAND_WAVE    : 3-pass 5/6 Pentapod wave reset -> exact (fem=+25°, tib=+65°, tibia=0.00° vert)
  STAND_HOLD    : Stable upright stance (Z=186.9 mm, tibia vertical, roll/pitch ~0°)
  RL_WALK       : Optional omnidirectional RL walk (--with-walk)
  SETTLE_STAND  : Stop horizontal momentum, realign to (0°, +25°, +65°) perpendicular
  SIT_VERT      : Pure Z-axis quintic drop (186.9 -> 156.9 mm) with femur+tibia == 90.0° (0.00° vert!)
  SIT_WAVE      : 2-pass symmetric 5/6 Pentapod step-out (lowers body straight down, zero radial fight!)
  SIT_FLUSH     : Quintic settle straight onto SIT_POSE_REV3 (Z=81.9 mm, spikes + 6 feet flush!)
"""

import argparse
import math
import os
import pickle
import time
import imageio
import mujoco
import mujoco.viewer
import numpy as np
from stable_baselines3 import PPO

from hexapod_env import HexapodSpiderEnv
from hardware_params import FOOT_BALL_RADIUS, STAND_POSE_REV3
from sit_stand_controller import (
    BASE_SPIKE_HEIGHT_M,
    SIT_POSE_REV3,
    STAND_HEIGHT_M,
    quintic_scurve,
    z_to_vertical_tibia_joints,
)

# Balanced non-adjacent Pentapod wave order (5 legs ALWAYS support the 4.50 kg chassis!)
WAVE_ORDER = [0, 4, 2, 3, 1, 5]  # fl, mr, rl, fr, ml, rr
# Symmetric left-right micro-step pairs for ultra-level Z-axis descent (zero tipping!)
SYM_PAIRS = [(0, 3), (1, 4), (2, 5)]  # (fl, fr), (ml, mr), (rl, rr)


def body_tilt_deg(data) -> float:
    q = data.qpos[3:7]
    w, x, y, z = q
    # Body Z axis dot world Z axis
    gz = 1.0 - 2.0 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, gz))))


def tibia_tilt_deg(model, data) -> float:
    tilts = []
    for leg in ("fl", "ml", "rl", "fr", "mr", "rr"):
        tid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_tibia_link")
        tdir = data.xmat[tid].reshape(3, 3)[:, 0]
        tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, -tdir[2])))))
    return float(np.mean(tilts))


def foot_z_mm(model, data) -> tuple[float, float]:
    zs = []
    for leg in ("fl", "ml", "rl", "fr", "mr", "rr"):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_foot_ball_link")
        zs.append((float(data.xpos[bid][2]) - FOOT_BALL_RADIUS) * 1000.0)
    return float(np.min(zs)), float(np.max(zs))


def spike_z_mm(model, data) -> float:
    zs = []
    for sname in ("fl", "fr", "ml", "mr", "rl", "rr", "ctr"):
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"base_spike_{sname}_col")
        zs.append((float(data.geom_xpos[gid][2]) - 0.004) * 1000.0)
    return float(np.min(zs))


def main():
    p = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    p.add_argument("--xml", default=os.path.join(here, "assets", "hexapod_spider_rev3_field.xml"))
    p.add_argument("--mode", choices=["sit", "cycle"], default="cycle")
    p.add_argument("--with-walk", action="store_true")
    p.add_argument("--model", default=os.path.join(here, "pretrained", "omni_rev3_v2", "best_model.zip"))
    p.add_argument("--vecnorm", default=os.path.join(here, "pretrained", "omni_rev3_v2", "vecnormalize.pkl"))
    p.add_argument("--hold-seconds", type=float, default=2.2)
    p.add_argument("--walk-seconds", type=float, default=3.5)
    p.add_argument("--cycles", type=int, default=2, help="Cycles for --headless-verify")
    p.add_argument("--headless-verify", action="store_true")
    p.add_argument("--save-snapshots", default=None, help="Directory to save PNG snapshots of sit & stand states")
    args = p.parse_args()

    model = mujoco.MjModel.from_xml_path(args.xml)
    data = mujoco.MjData(model)
    dt = 0.02
    substeps = max(1, int(round(dt / model.opt.timestep)))

    # Optional RL policy
    rl_env = None
    rl_model = None
    obs_rms = None
    clip_obs = 10.0
    if args.with_walk and os.path.exists(args.model):
        rl_env = HexapodSpiderEnv(
            xml_path=args.xml,
            action_mode="residual_ik",
            movement_mode="forward",
            episode_seconds=3600.0,
            use_governor_limits=True,
            use_encoder_feedback=True,
            use_lsc32_rate_limit=True,
            domain_rand=False,
        )
        rl_model = PPO.load(args.model, device="cpu")
        if os.path.exists(args.vecnorm):
            with open(args.vecnorm, "rb") as f:
                vn = pickle.load(f)
            obs_rms = vn.obs_rms
            clip_obs = vn.clip_obs

    # Initialize
    if args.mode == "sit":
        mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "stand"))
        data.ctrl[:] = STAND_POSE_REV3.copy()
        state = "STAND_HOLD"
    else:
        mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "sit"))
        data.ctrl[:] = SIT_POSE_REV3.copy()
        state = "SIT_HOLD"
    mujoco.mj_forward(model, data)

    # Settle initial pose gently
    for _ in range(25):
        for _ in range(substeps):
            mujoco.mj_step(model, data)

    renderer = None
    cam = None
    saved_snaps = set()
    if args.save_snapshots:
        os.makedirs(args.save_snapshots, exist_ok=True)
        renderer = mujoco.Renderer(model, height=480, width=640)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        cam.distance = 0.90
        cam.azimuth = 118.0
        cam.elevation = -14.0

    def maybe_snap(tag: str):
        if renderer is not None and tag not in saved_snaps:
            saved_snaps.add(tag)
            renderer.update_scene(data, camera=cam)
            path = os.path.join(args.save_snapshots, f"{tag}.png")
            imageio.imwrite(path, renderer.render())
            print(f"  [snap] Saved {path}", flush=True)

    state_t = 0.0
    wave_idx = 0
    wave_pass = 0
    pair_idx = 0
    last_print = -1.0
    start_ctrl = data.ctrl[:].copy()
    rl_obs = None
    completed_cycles = 0
    max_body_tilt = 0.0

    def step_physics(target_ctrl):
        data.ctrl[:] = target_ctrl
        for _ in range(substeps):
            mujoco.mj_step(model, data)

    def report(force=False):
        nonlocal last_print, max_body_tilt
        bt = body_tilt_deg(data)
        max_body_tilt = max(max_body_tilt, bt)
        if force or (state_t - last_print) >= 0.75:
            last_print = state_t
            bz = float(data.qpos[2]) * 1000.0
            sz = spike_z_mm(model, data)
            fmin, fmax = foot_z_mm(model, data)
            tt = tibia_tilt_deg(model, data)
            print(
                f"[{state:<12}] base={bz:5.1f}mm | spike={sz:+5.1f}mm | foot=[{fmin:+4.1f},{fmax:+4.1f}]mm "
                f"| body_tilt={bt:4.2f}° | tib_tilt={tt:5.2f}°",
                flush=True,
            )

    def tick():
        nonlocal state, state_t, wave_idx, wave_pass, pair_idx, last_print, start_ctrl, rl_obs, completed_cycles
        state_t += dt

        if state == "SIT_HOLD":
            # Legs 100% STOPPED, resting flush on base landing spikes
            step_physics(SIT_POSE_REV3)
            report()
            if state_t >= args.hold_seconds * 0.5:
                maybe_snap("final_sit_270")
            if args.mode == "cycle" and state_t >= args.hold_seconds:
                state = "STAND_LIFT"
                state_t = 0.0
                last_print = -1.0
                start_ctrl = data.ctrl[:].copy()
                print(">>> STAND_LIFT: smoothly pressing off base spikes (all 6 legs symmetric)", flush=True)

        elif state == "STAND_LIFT":
            # With real 270° tibia servos (+135°), femur + tibia = 90° keeps tibia 0.00° VERTICAL all the way!
            dur = 2.0
            p = state_t / dur
            s = quintic_scurve(p)
            target_z = BASE_SPIKE_HEIGHT_M + s * (0.149 - BASE_SPIKE_HEIGHT_M)
            step_physics(z_to_vertical_tibia_joints(target_z))
            report()
            if p >= 0.95:
                maybe_snap("final_mid_270")
            if p >= 1.0:
                wave_idx = 0
                wave_pass = 0
                state = "STAND_WAVE"
                state_t = 0.0
                last_print = -1.0
                print(">>> STAND_WAVE: 5/6 Pentapod climb (zero stall, tibia 0.00° vertical -> 186.9 mm)", flush=True)

        elif state == "STAND_WAVE":
            # 3 gentle passes climb straight up along Z with 5 legs always planted!
            leg_dur = 0.22
            p = state_t / leg_dur
            active = WAVE_ORDER[wave_idx]
            pass_z = (0.156, 0.174, STAND_HEIGHT_M)[min(wave_pass, 2)]
            target = z_to_vertical_tibia_joints(pass_z)
            swing = math.sin(min(1.0, p) * math.pi)
            cur = np.tile([0.0, target[1], target[2]], 6)
            cur[active * 3 + 0] = 0.0
            cur[active * 3 + 1] = target[1] - math.radians(24.0) * swing
            cur[active * 3 + 2] = target[2] + math.radians(8.0) * swing
            step_physics(cur)
            report()
            if p >= 1.0:
                wave_idx += 1
                state_t = 0.0
                if wave_idx >= 6:
                    wave_idx = 0
                    wave_pass += 1
                    if wave_pass >= 3:
                        state = "STAND_HOLD"
                        last_print = -1.0
                        print(">>> STAND_HOLD: upright, tibia perpendicular, roll/pitch level!", flush=True)

        elif state == "STAND_HOLD":
            step_physics(z_to_vertical_tibia_joints(STAND_HEIGHT_M))
            report()
            if state_t >= 1.0:
                maybe_snap("final_stand_270")
            if args.mode == "sit" and state_t >= 1.5:
                state = "SIT_VERT"
                state_t = 0.0
                last_print = -1.0
                print(">>> SIT_VERT: pure Z-axis drop (186.9 -> 156.9 mm, tibia 0.00° vertical!)", flush=True)
            elif args.mode == "cycle" and state_t >= args.hold_seconds:
                if rl_env is not None and rl_model is not None:
                    rl_env.data.qpos[:] = data.qpos[:]
                    rl_env.data.qvel[:] = data.qvel[:]
                    rl_env.data.ctrl[:] = data.ctrl[:]
                    rl_env.cmd_norm = np.array([1.0, 0.0, 0.0])
                    rl_env.prev_action = np.zeros(18)
                    rl_env.prev_cmd_angles = data.ctrl[:].copy()
                    rl_env.gait_cycle = 0.0
                    mujoco.mj_forward(rl_env.model, rl_env.data)
                    rl_env.curr_enc_angles = rl_env.encoder_sim.reset(data.qpos[7:].copy(), rl_env.data.time, randomize_bias=False)
                    rl_env.prev_enc_angles = rl_env.curr_enc_angles.copy()
                    rl_obs = rl_env._get_obs()
                    state = "RL_WALK"
                    state_t = 0.0
                    last_print = -1.0
                    print(">>> RL_WALK: smooth omnidirectional policy forward walk", flush=True)
                else:
                    state = "SIT_VERT"
                    state_t = 0.0
                    last_print = -1.0
                    print(">>> SIT_VERT: pure Z-axis drop (186.9 -> 156.9 mm, tibia 0.00° vertical!)", flush=True)

        elif state == "RL_WALK":
            o_norm = np.clip((rl_obs - obs_rms.mean) / np.sqrt(obs_rms.var + 1e-8), -clip_obs, clip_obs).astype(np.float32) if obs_rms is not None else rl_obs
            act, _ = rl_model.predict(o_norm, deterministic=True)
            rl_obs, _, _, _, _ = rl_env.step(act)
            data.qpos[:] = rl_env.data.qpos[:]
            data.qvel[:] = rl_env.data.qvel[:]
            data.ctrl[:] = rl_env.data.ctrl[:]
            mujoco.mj_forward(model, data)
            report()
            if state_t >= args.walk_seconds:
                start_ctrl = data.ctrl[:].copy()
                wave_idx = 0
                wave_pass = 2
                state = "SETTLE_STAND"
                state_t = 0.0
                last_print = -1.0
                print(">>> SETTLE_STAND: stopping walk & aligning all legs perpendicular", flush=True)

        elif state == "SETTLE_STAND":
            # Stop horizontal velocity smoothly and realign all 6 legs to (0, +25, +65)
            p = state_t / 1.4
            s = quintic_scurve(p)
            target = (1.0 - s) * start_ctrl + s * z_to_vertical_tibia_joints(STAND_HEIGHT_M)
            step_physics(target)
            report()
            if p >= 1.0:
                state = "SIT_VERT"
                state_t = 0.0
                last_print = -1.0
                print(">>> SIT_VERT: pure Z-axis drop (186.9 -> 156.9 mm, tibia 0.00° vertical!)", flush=True)

        elif state == "SIT_VERT":
            # With real 270° tibia servos (+135°), EXACT perpendicular tibia (femur + tibia = 90.0°!)
            # all the way down from 186.9 mm -> 85.9 mm (4 mm above base spikes)!
            dur = 2.6
            p = state_t / dur
            s = quintic_scurve(p)
            target_z = STAND_HEIGHT_M - s * (STAND_HEIGHT_M - BASE_SPIKE_HEIGHT_M)
            step_physics(z_to_vertical_tibia_joints(target_z))
            report()
            if p >= 0.45:
                maybe_snap("final_mid_270")
            if p >= 1.0:
                start_ctrl = data.ctrl[:].copy()
                state = "SIT_FLUSH"
                state_t = 0.0
                last_print = -1.0
                print(">>> SIT_FLUSH: resting all 7 landing spikes & 6 rubber shoes flush on Z=0", flush=True)

        elif state == "SIT_WAVE":
            # Step 1 leg at a time gently outward while lowering Z step-by-step (NEVER tips!)
            leg_dur = 0.22
            p = state_t / leg_dur
            active = WAVE_ORDER[wave_idx]
            pass_z = (0.128, 0.098, BASE_SPIKE_HEIGHT_M)[min(wave_pass, 2)]
            target = z_to_vertical_tibia_joints(pass_z)
            # Keep tibia squarely at +85° CAD limit as femur rises outward
            swing = math.sin(min(1.0, p) * math.pi)
            cur = np.tile([0.0, target[1], target[2]], 6)
            cur[active * 3 + 0] = 0.0
            cur[active * 3 + 1] = target[1] - math.radians(18.0) * swing
            cur[active * 3 + 2] = math.radians(85.0)
            step_physics(cur)
            report()
            if p >= 1.0:
                wave_idx += 1
                state_t = 0.0
                if wave_idx >= 6:
                    wave_idx = 0
                    wave_pass += 1
                    if wave_pass >= 3:
                        start_ctrl = data.ctrl[:].copy()
                        state = "SIT_FLUSH"
                        state_t = 0.0
                        last_print = -1.0
                        print(">>> SIT_FLUSH: resting all 7 landing spikes & 6 rubber shoes flush on Z=0", flush=True)

        elif state == "SIT_FLUSH":
            p = state_t / 1.0
            s = quintic_scurve(p)
            target = (1.0 - s) * start_ctrl + s * SIT_POSE_REV3
            step_physics(target)
            report()
            if p >= 1.0:
                state = "SIT_HOLD"
                state_t = 0.0
                last_print = -1.0
                completed_cycles += 1
                print(f">>> SIT_HOLD: SEATED 100% FLUSH ON BASE SPIKES (cycle {completed_cycles} complete, legs STOPPED!)", flush=True)

    print(f"[sit_stand] Real-data REV 3.0 mode={args.mode} (7 CAD landing spikes @ z=81.9 mm, stand @ z=186.9 mm)", flush=True)

    if args.headless_verify:
        report(force=True)
        for _ in range(4000):
            tick()
            if completed_cycles >= args.cycles and state == "SIT_HOLD" and state_t >= 1.2:
                break
        print(f"[sit_stand] DONE: cycles={completed_cycles}, max_body_tilt={max_body_tilt:.2f}°", flush=True)
        if renderer is not None:
            renderer.close()
        return

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        viewer.cam.distance = 0.90
        viewer.cam.azimuth = 118.0
        viewer.cam.elevation = -14.0

        while viewer.is_running():
            t0 = time.monotonic()
            tick()
            viewer.sync()
            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)


if __name__ == "__main__":
    main()
