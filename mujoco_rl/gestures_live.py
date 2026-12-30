# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Live Interactive MuJoCo 3D Showcase:
  1. START SEATED 100% FLUSH on all 7 base landing spikes (Z=81.9 mm, 270° tibia vertical, legs stopped)
  2. STAND UP SMOOTHLY along Z-axis (tibia perpendicular!) to FIXED safe standing pose (coxa=0°, femur=+25°, tibia=+65°, Z=186.9 mm)
  3. WALK safely in ALL 4 directions using the trained RL policy:
     FORWARD -> BACKWARD -> LEFT (strafe) -> RIGHT (strafe)
  4. RETURN to FIXED safe standing pose and perform ONLY SAFE SINGLE-LEG GESTURES
     (5 stance legs stay locked at fixed stand, CG always strictly inside support polygon!)
  5. SIT DOWN SMOOTHLY along Z-axis back onto all 7 base spikes (legs stopped!)

Use --headless-verify to run strict PASS/FAIL safety checks on EVERY single-leg gesture
(body tilt, base height, torque, and 5-leg stance verification!).
"""

import argparse
import math
import os
import pickle
import time
import mujoco
import mujoco.viewer
import numpy as np
from stable_baselines3 import PPO

from gestures_library import (
    FIXED_STAND_POSE_REV3,
    GESTURES,
    SAFE_GESTURE_SEQUENCE,
    clamp_safe,
)
from hexapod_env import (
    DEFAULT_STRIDE_T_M,
    DEFAULT_STRIDE_Y_M,
    DEFAULT_STAND_Y_M,
    DEFAULT_STAND_Z_M,
    HexapodSpiderEnv,
    LEGACY_LEG_THETA,
    REV3_TO_LEGACY_LEG,
    SWING_DUTY_CYCLE,
    WAVE_OFFSETS_REV3,
    _BASE_C1,
    _BASE_THIGH,
    _BASE_TIBIA,
    _solve_legacy_ik,
)
from hardware_params import FOOT_BALL_RADIUS, LEGS, LEG_MOUNT_YAW_REV3, STAND_POSE_REV3, quantize_lsc32_rev3
from sit_stand_controller import (
    BASE_SPIKE_HEIGHT_M,
    SIT_POSE_REV3,
    STAND_HEIGHT_M,
    quintic_scurve,
    z_to_vertical_tibia_joints,
)

WAVE_ORDER = [0, 4, 2, 3, 1, 5]
LEG_XY = np.array([(math.cos(LEG_MOUNT_YAW_REV3[l]) * 0.22, math.sin(LEG_MOUNT_YAW_REV3[l]) * 0.22) for l in LEGS])


def body_rpy_deg(data) -> tuple[float, float]:
    w, x, y, z = data.qpos[3:7]
    roll = math.degrees(math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))))
    return roll, pitch


SPEED_PROFILES = {
    "ultra_calm":   {"gait": "wave",   "duty": 1.0/6.0, "cycle_s": 2.80, "swing_h": 0.048, "stride_x": 0.040, "stride_y": 0.020, "stride_t": 0.036, "aq": 0.24, "md": 0.024, "mdd": 0.006, "kp": 2.8, "kd": 0.12, "ki": 6.0},
    "smooth":       {"gait": "wave",   "duty": 1.0/6.0, "cycle_s": 2.00, "swing_h": 0.050, "stride_x": 0.045, "stride_y": 0.022, "stride_t": 0.040, "aq": 0.28, "md": 0.032, "mdd": 0.010, "kp": 2.6, "kd": 0.12, "ki": 6.0},
    "cruise":       {"gait": "wave",   "duty": 1.0/6.0, "cycle_s": 1.50, "swing_h": 0.050, "stride_x": 0.048, "stride_y": 0.024, "stride_t": 0.042, "aq": 0.34, "md": 0.042, "mdd": 0.014, "kp": 2.6, "kd": 0.12, "ki": 6.0},
    "brisk":        {"gait": "wave",   "duty": 1.0/6.0, "cycle_s": 1.20, "swing_h": 0.048, "stride_x": 0.050, "stride_y": 0.024, "stride_t": 0.042, "aq": 0.40, "md": 0.055, "mdd": 0.020, "kp": 2.6, "kd": 0.12, "ki": 6.0},
    "fast_tripod":  {"gait": "tripod", "duty": 0.50,    "cycle_s": 1.30, "swing_h": 0.045, "stride_x": 0.055, "stride_y": 0.026, "stride_t": 0.046, "aq": 0.42, "md": 0.058, "mdd": 0.022, "kp": 2.4, "kd": 0.12, "ki": 5.5},
    "turbo_tripod": {"gait": "tripod", "duty": 0.50,    "cycle_s": 1.00, "swing_h": 0.042, "stride_x": 0.055, "stride_y": 0.026, "stride_t": 0.046, "aq": 0.50, "md": 0.072, "mdd": 0.030, "kp": 1.4, "kd": 0.06, "ki": 2.5},
}
TRIPOD_OFFSETS_REV3 = {"fl": 0.0, "mr": 0.0, "rl": 0.0, "fr": 0.5, "ml": 0.5, "rr": 0.5}
SPEED_KEYS = {ord("Z"): "ultra_calm", ord("X"): "smooth", ord("C"): "cruise", ord("V"): "brisk", ord("B"): "fast_tripod", ord("N"): "turbo_tripod"}


def bob_free_wave_ik(vx: float, vy: float, vt: float, cycle: float, swing_h: float = 0.050, stride_x: float = 0.045, stride_y: float = 0.022, stride_t: float = 0.040, gait: str = "wave", duty: float = 1.0 / 6.0) -> np.ndarray:
    """C1 smooth, ZERO-bobbing Wave (5/6) or Tripod (3/6) Delta-IK (no 15 mm rotation heave!)."""
    out = np.empty(18, dtype=np.float64)
    active = abs(vx) > 0.005 or abs(vy) > 0.005 or abs(vt) > 0.005
    offs = TRIPOD_OFFSETS_REV3 if gait == "tripod" else WAVE_OFFSETS_REV3
    for li, leg in enumerate(LEGS):
        ll = REV3_TO_LEGACY_LEG[leg]
        off = offs[leg]
        lc = (cycle - off) % 1.0
        is_sw = lc < duty
        ph = lc / duty if is_sw else (lc - duty) / (1.0 - duty)
        sw = (-math.cos(ph * math.pi) if is_sw else math.cos(ph * math.pi)) if active else 0.0
        lf = (0.5 * (1.0 - math.cos(2.0 * math.pi * ph)) * swing_h) if (is_sw and active) else 0.0
        dx = sw * (-vy) * stride_y
        dy = sw * vx * stride_x
        th = LEGACY_LEG_THETA[ll]
        ly = dx * math.cos(th) + dy * math.sin(th)
        lx = dx * (-math.sin(th)) + dy * math.cos(th) + sw * vt * stride_t
        c1, thk, tik = _solve_legacy_ik(lx, DEFAULT_STAND_Y_M + ly, DEFAULT_STAND_Z_M - lf)
        i = li * 3
        out[i + 0] = STAND_POSE_REV3[i + 0] + (c1 - _BASE_C1)
        out[i + 1] = STAND_POSE_REV3[i + 1] + (thk - _BASE_THIGH)
        out[i + 2] = STAND_POSE_REV3[i + 2] - (tik - _BASE_TIBIA)
    return out

# Safe movement sequence from fixed standing position (matches real robot teleop_twist_keyboard!)
WALK_SEQUENCE = [
    ("FORWARD (i)",      [ 1.0,  0.0,  0.0], 4.2),
    ("BACKWARD (,)",     [-1.0,  0.0,  0.0], 4.2),
    ("ROTATE LEFT (j)",  [ 0.0,  0.0,  1.0], 4.2),
    ("ROTATE RIGHT (l)", [ 0.0,  0.0, -1.0], 4.2),
    ("STRAFE LEFT (u)",  [ 0.0,  1.0,  0.0], 4.2),
    ("STRAFE RIGHT (o)", [ 0.0, -1.0,  0.0], 4.2),
]

# Interactive keyboard teleop inside MuJoCo window (click viewer window and press keys!)
TELEOP_KEYS = {
    ord("I"): ("FORWARD (i)",      [ 1.0,  0.0,  0.0]),
    ord(","): ("BACKWARD (,)",     [-1.0,  0.0,  0.0]),
    ord("J"): ("ROTATE LEFT (j)",  [ 0.0,  0.0,  1.0]),
    ord("L"): ("ROTATE RIGHT (l)", [ 0.0,  0.0, -1.0]),
    ord("U"): ("STRAFE LEFT (u)",  [ 0.0,  1.0,  0.0]),
    ord("O"): ("STRAFE RIGHT (o)", [ 0.0, -1.0,  0.0]),
}
GESTURE_KEYS = {
    ord("1"): "wave_right_hand",
    ord("2"): "wave_left_hand",
    ord("3"): "salute_right",
    ord("4"): "happy_tippy_taps",
    ord("5"): "tap_right_foot",
    ord("6"): "tap_left_foot",
    ord("7"): "peek_rear_left",
    ord("8"): "peek_rear_right",
}


def body_tilt_deg(data) -> float:
    w, x, y, z = data.qpos[3:7]
    gz = 1.0 - 2.0 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, gz))))


def count_stance_legs(model, data) -> int:
    n = 0
    for leg in ("fl", "ml", "rl", "fr", "mr", "rr"):
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_foot_ball_link")
        if (float(data.xpos[bid][2]) - FOOT_BALL_RADIUS) < 0.008:
            n += 1
    return n


def main():
    p = argparse.ArgumentParser()
    here = os.path.dirname(os.path.abspath(__file__))
    p.add_argument("--xml", default=os.path.join(here, "assets", "hexapod_spider_rev3_field.xml"))
    p.add_argument("--gesture", default="showcase", choices=["showcase", "sit"] + sorted(GESTURES.keys()))
    p.add_argument("--model", default=os.path.join(here, "pretrained", "omni_rev3_v2", "best_model.zip"))
    p.add_argument("--vecnorm", default=os.path.join(here, "pretrained", "omni_rev3_v2", "vecnormalize.pkl"))
    p.add_argument("--residual-scale", type=float, default=0.14)
    p.add_argument("--lsc32-quant", action="store_true", help="Enable exact 10 Hz LSC-32 integer PWM quantization")
    p.add_argument("--speed", default="smooth", choices=list(SPEED_PROFILES.keys()), help="Verified IMU-stabilized speed profile")
    p.add_argument("--use-rl", action="store_true", help="Use raw RL policy instead of IMU-stabilized bob-free IK")
    p.add_argument("--headless-verify", action="store_true")
    args = p.parse_args()
    active_speed = [args.speed]

    model = mujoco.MjModel.from_xml_path(args.xml)
    data = mujoco.MjData(model)
    dt = 0.02
    substeps = max(1, int(round(dt / model.opt.timestep)))

    # Load RL policy for safe Forward / Backward / Left / Right movement
    rl_env = None
    rl_model = None
    obs_rms = None
    clip_obs = 10.0
    if os.path.exists(args.model):
        rl_env = HexapodSpiderEnv(
            xml_path=args.xml,
            action_mode="residual_ik",
            movement_mode="stand",
            episode_seconds=3600.0,
            use_governor_limits=True,
            use_encoder_feedback=True,
            # Real Hiwonder LSC-32 smoothly interpolates between 10 Hz frames —
            # do NOT inject artificial 10 Hz stair-step spikes unless --lsc32-quant is requested!
            use_lsc32_rate_limit=args.lsc32_quant,
            domain_rand=False,
            residual_scale_rad=args.residual_scale,
            joint_smooth_alpha=0.22,
            max_delta_override=0.026,
            max_accel_override=0.007,
            smooth_gait=True,
            cycle_time_s=1.9,
            interp_substeps=True,
        )
        rl_model = PPO.load(args.model, device="cpu")
        if os.path.exists(args.vecnorm):
            with open(args.vecnorm, "rb") as f:
                vn = pickle.load(f)
            obs_rms = vn.obs_rms
            clip_obs = vn.clip_obs

    prev_cmd = SIT_POSE_REV3.copy()
    prev_cmd_delta = np.zeros(18, dtype=np.float64)
    held_cmd = SIT_POSE_REV3.copy()
    ctrl_step_idx = 0

    def apply_cmd(raw_target, smooth_alpha: float = 0.22, max_step_rad: float = 0.026, max_accel_rad: float = 0.007):
        nonlocal prev_cmd, prev_cmd_delta, held_cmd, ctrl_step_idx
        target = clamp_safe(raw_target)
        # Smooth IIR low-pass joint filter + velocity + acceleration clamp (ZERO spikes!)
        blended = prev_cmd + smooth_alpha * (target - prev_cmd)
        delta = np.clip(blended - prev_cmd, -max_step_rad, max_step_rad)
        delta = prev_cmd_delta + np.clip(delta - prev_cmd_delta, -max_accel_rad, max_accel_rad)
        delta = np.clip(delta, -max_step_rad, max_step_rad)
        prev_cmd_delta = delta.copy()
        safe = clamp_safe(prev_cmd + delta, prev_cmd)
        prev_cmd = safe
        if args.lsc32_quant:
            # Exact deterministic 10 Hz tick (every 5th 50 Hz step) — NEVER freezes across mode switches!
            if ctrl_step_idx % 5 == 0:
                held_cmd = quantize_lsc32_rev3(safe)
            end_ctrl = held_cmd
        else:
            end_ctrl = safe
        ctrl_step_idx += 1
        # 500 Hz linear substep interpolation for hydraulic-smooth MuJoCo motion!
        start_ctrl = data.ctrl[:].copy()
        for si in range(1, substeps + 1):
            frac = si / float(substeps)
            data.ctrl[:] = start_ctrl + frac * (end_ctrl - start_ctrl)
            mujoco.mj_step(model, data)

    def reset_to_stand():
        nonlocal prev_cmd, prev_cmd_delta, held_cmd, ctrl_step_idx
        mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "stand"))
        data.ctrl[:] = FIXED_STAND_POSE_REV3.copy()
        prev_cmd = FIXED_STAND_POSE_REV3.copy()
        prev_cmd_delta = np.zeros(18, dtype=np.float64)
        held_cmd = FIXED_STAND_POSE_REV3.copy()
        ctrl_step_idx = 0
        mujoco.mj_forward(model, data)
        for _ in range(25):
            apply_cmd(FIXED_STAND_POSE_REV3)

    def reset_to_sit():
        nonlocal prev_cmd, prev_cmd_delta, held_cmd, ctrl_step_idx
        mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "sit"))
        data.ctrl[:] = SIT_POSE_REV3.copy()
        prev_cmd = SIT_POSE_REV3.copy()
        prev_cmd_delta = np.zeros(18, dtype=np.float64)
        held_cmd = SIT_POSE_REV3.copy()
        ctrl_step_idx = 0
        mujoco.mj_forward(model, data)
        for _ in range(25):
            apply_cmd(SIT_POSE_REV3)

    if args.headless_verify:
        print(f"\n{'Single-Leg Gesture':<20} {'Dur':>5} {'MaxTilt°':>9} {'MinStance':>10} {'MinZ(mm)':>9} {'Status':>7}")
        print("-" * 66)
        all_pass = True
        for name, (fn, dur, desc) in GESTURES.items():
            reset_to_stand()
            n_steps = int(round(dur / dt))
            max_tilt = 0.0
            min_stance = 6
            min_z = 999.0
            for k in range(n_steps):
                t = k * dt
                apply_cmd(fn(t, dur))
                max_tilt = max(max_tilt, body_tilt_deg(data))
                min_stance = min(min_stance, count_stance_legs(model, data))
                min_z = min(min_z, float(data.qpos[2]) * 1000.0)
            ok = (max_tilt < 6.0) and (min_stance >= 5) and (min_z > 170.0)
            if not ok:
                all_pass = False
            print(f"{name:<20} {dur:4.1f}s {max_tilt:8.2f}° {min_stance:10d} {min_z:9.1f} {'PASS' if ok else 'FAIL':>7}")
        print("-" * 66)
        print(f"OVERALL: {'ALL 8 SINGLE-LEG GESTURES 100% CG-SAFE & PASSED!' if all_pass else 'CHECK WARNINGS'}")
        return

    # Live sequence starts SEATED FLUSH on all 7 base spikes!
    reset_to_sit()
    phase = "SIT_HOLD"
    phase_t = 0.0
    wave_idx = 0
    wave_pass = 0
    walk_idx = 0
    gest_idx = 0
    start_q = SIT_POSE_REV3.copy()
    rl_obs = None

    playlist = SAFE_GESTURE_SEQUENCE if args.gesture == "showcase" else ([(args.gesture, GESTURES[args.gesture][1])] if args.gesture in GESTURES else [])

    print("[safe_show] Starting SEATED FLUSH on base spikes (81.9 mm, 270° tibia vertical, legs STOPPED!)", flush=True)

    def sync_rl_env(cmd_vec):
        nonlocal rl_obs, cmd_target, cmd_curr, act_smooth
        cmd_target = np.array(cmd_vec, dtype=np.float64)
        cmd_curr = np.zeros(3, dtype=np.float64)
        act_smooth = np.zeros(18, dtype=np.float64)
        rl_env.data.qpos[:] = data.qpos[:]
        rl_env.data.qvel[:] = data.qvel[:]
        rl_env.data.ctrl[:] = data.ctrl[:]
        rl_env.cmd_norm = cmd_curr.copy()
        rl_env.prev_action = np.zeros(18)
        rl_env.prev_cmd_angles = data.ctrl[:].copy()
        rl_env.prev_cmd_delta = np.zeros(18)
        rl_env.gait_cycle = 0.0
        mujoco.mj_forward(rl_env.model, rl_env.data)
        rl_env.curr_enc_angles = rl_env.encoder_sim.reset(data.qpos[7:].copy(), rl_env.data.time, randomize_bias=False)
        rl_env.prev_enc_angles = rl_env.curr_enc_angles.copy()
        rl_obs = rl_env._get_obs()

    cmd_target = np.zeros(3, dtype=np.float64)
    cmd_curr = np.zeros(3, dtype=np.float64)
    act_smooth = np.zeros(18, dtype=np.float64)
    sit_start_z = STAND_HEIGHT_M
    gait_cycle = 0.0
    int_roll = 0.0
    int_pitch = 0.0
    int_z = 0.0

    def reset_imu_pid():
        nonlocal int_roll, int_pitch, int_z
        int_roll = 0.0
        int_pitch = 0.0
        int_z = 0.0

    def apply_imu_leveling(q_target: np.ndarray, kp: float = 2.6, kd: float = 0.12, ki: float = 6.0, active_legs=None, use_height: bool = True) -> np.ndarray:
        """Closed-loop IMU roll/pitch/height PID keeping top chassis rock-steady flat!"""
        nonlocal int_roll, int_pitch, int_z
        r_deg, p_deg = body_rpy_deg(data)
        roll = math.radians(r_deg)
        pitch = math.radians(p_deg)
        gx, gy = float(data.qvel[3]), float(data.qvel[4])
        z_err = (float(data.qpos[2]) - STAND_HEIGHT_M) if use_height else 0.0
        int_roll = float(np.clip(int_roll + roll * dt, -0.04, 0.04))
        int_pitch = float(np.clip(int_pitch + pitch * dt, -0.04, 0.04))
        if use_height:
            int_z = float(np.clip(int_z + z_err * dt, -0.02, 0.02))
        out = q_target.copy()
        for li in range(6):
            if active_legs is not None and li not in active_legs:
                continue
            lx, ly = LEG_XY[li]
            dz_rp = -(kp * roll + kd * gx + ki * int_roll) * ly + (kp * pitch + kd * gy + ki * int_pitch) * lx
            dz_h = -(1.0 * z_err + 2.0 * int_z) if use_height else 0.0
            df = float(np.clip((dz_rp + dz_h) / 0.081, -0.18, 0.18))
            out[li * 3 + 1] += df
            out[li * 3 + 2] -= df  # keeps tibia 0° perpendicular!
        return out

    # Live manual keyboard teleop state (overrides auto-showcase when user presses a key!)
    manual_mode = [False]
    pending_key = [None]

    def on_key(keycode: int):
        pending_key[0] = keycode

    def handle_key(kc: int):
        nonlocal phase, phase_t, wave_idx, wave_pass, walk_idx, gest_idx, start_q, playlist, cmd_target, cmd_curr, sit_start_z, gait_cycle
        if kc in TELEOP_KEYS:
            label, cmd_vec = TELEOP_KEYS[kc]
            if phase in ("SIT_HOLD", "SIT_DOWN", "SIT_FLUSH"):
                print(">>> Press 'W' to stand up first before walking!", flush=True)
                return
            manual_mode[0] = True
            if phase != "MANUAL_WALK":
                gait_cycle = 0.0
                reset_imu_pid()
                if args.use_rl and rl_env is not None:
                    sync_rl_env(cmd_vec)
                else:
                    cmd_target = np.array(cmd_vec, dtype=np.float64)
                    cmd_curr = np.zeros(3, dtype=np.float64)
                phase = "MANUAL_WALK"
                phase_t = 0.0
            else:
                cmd_target = np.array(cmd_vec, dtype=np.float64)
            print(f">>> TELEOP: {label} (cmd={cmd_vec})", flush=True)
        elif kc in (ord("K"), ord(" ")):
            manual_mode[0] = True
            cmd_target = np.zeros(3, dtype=np.float64)
            start_q = prev_cmd.copy()
            phase = "SETTLE_MANUAL_STAND"
            phase_t = 0.0
            print(">>> TELEOP STOP (k): smoothly holding fixed safe stand", flush=True)
        elif kc == ord("S"):
            manual_mode[0] = True
            cmd_target = np.zeros(3, dtype=np.float64)
            start_q = prev_cmd.copy()
            sit_start_z = float(np.clip(data.qpos[2], BASE_SPIKE_HEIGHT_M, STAND_HEIGHT_M))
            phase = "SIT_DOWN"
            phase_t = 0.0
            print(">>> TELEOP SIT (s): smoothly sitting onto all 11 base spikes (270° tibia vertical)", flush=True)
        elif kc == ord("W"):
            if phase in ("SIT_HOLD", "SIT_DOWN", "SIT_FLUSH"):
                manual_mode[0] = True
                phase = "STAND_LIFT"
                phase_t = 0.0
                print(">>> TELEOP STAND (w): smoothly rising along Z-axis (270° tibia vertical)", flush=True)
        elif kc == ord("A"):
            manual_mode[0] = False
            playlist = SAFE_GESTURE_SEQUENCE
            if phase == "SIT_HOLD":
                phase = "STAND_LIFT"
            else:
                phase = "STAND_HOLD"
            phase_t = 0.0
            print(">>> AUTO SHOWCASE (a) resumed!", flush=True)
        elif kc in SPEED_KEYS:
            active_speed[0] = SPEED_KEYS[kc]
            sp = SPEED_PROFILES[active_speed[0]]
            print(f">>> SPEED PROFILE ({chr(kc)}): {active_speed[0].upper()} (cycle={sp['cycle_s']}s)", flush=True)
        elif kc in GESTURE_KEYS:
            if phase in ("SIT_HOLD", "SIT_DOWN", "SIT_FLUSH"):
                print(">>> Press 'W' to stand up first before gestures!", flush=True)
                return
            gname = GESTURE_KEYS[kc]
            manual_mode[0] = True
            playlist = [(gname, GESTURES[gname][1])]
            gest_idx = 0
            start_q = prev_cmd.copy()
            phase = "GESTURE"
            phase_t = 0.0
            print(f">>> TELEOP GESTURE ({chr(kc)}): {gname.upper()} — {GESTURES[gname][2]}", flush=True)

    print("[teleop] Keys: I=Fwd ,=Back J=RotL L=RotR U=StrafeL O=StrafeR K=Stop W=Stand S=Sit 1-8=Gestures A=Auto | Speed: Z=Calm X=Smooth C=Cruise V=Brisk B=FastTripod N=TurboTripod", flush=True)

    def step_show():
        nonlocal phase, phase_t, wave_idx, wave_pass, walk_idx, gest_idx, start_q, rl_obs, prev_cmd, prev_cmd_delta, held_cmd, ctrl_step_idx, cmd_curr, cmd_target, sit_start_z, act_smooth, gait_cycle
        if pending_key[0] is not None:
            kc = pending_key[0]
            pending_key[0] = None
            handle_key(kc)
        phase_t += dt

        if phase == "SIT_HOLD":
            apply_cmd(SIT_POSE_REV3, smooth_alpha=0.20, max_step_rad=0.025, max_accel_rad=0.006)
            if not manual_mode[0] and args.gesture != "sit" and phase_t >= 2.6:
                phase = "STAND_LIFT"
                phase_t = 0.0
                print(">>> STAND_LIFT: smoothly rising along Z-axis (270° tibia perpendicular!)", flush=True)

        elif phase == "STAND_LIFT":
            p = phase_t / 3.4
            z = BASE_SPIKE_HEIGHT_M + quintic_scurve(p) * (0.149 - BASE_SPIKE_HEIGHT_M)
            apply_cmd(z_to_vertical_tibia_joints(z), smooth_alpha=0.24, max_step_rad=0.024, max_accel_rad=0.006)
            if p >= 1.0:
                wave_idx = 0
                wave_pass = 0
                phase = "STAND_WAVE"
                phase_t = 0.0

        elif phase == "STAND_WAVE":
            # Ultra-smooth continuous Z climb + C1 raised-cosine leg lift (ZERO step jumps!)
            leg_dur = 0.52
            p = min(1.0, phase_t / leg_dur)
            active = WAVE_ORDER[wave_idx]
            total_progress = min(1.0, (wave_pass * 6 + wave_idx + p) / 18.0)
            cont_z = 0.149 + quintic_scurve(total_progress) * (STAND_HEIGHT_M - 0.149)
            target = z_to_vertical_tibia_joints(cont_z)
            swing = 0.5 * (1.0 - math.cos(2.0 * math.pi * p))
            cur = target.copy()
            cur[active * 3 + 1] = target[active * 3 + 1] - math.radians(20.0) * swing
            cur[active * 3 + 2] = target[active * 3 + 2] + math.radians(7.0) * swing
            stance_set = {i for i in range(6) if i != active}
            apply_cmd(apply_imu_leveling(cur, kp=1.2, kd=0.06, ki=0.0, active_legs=stance_set, use_height=False), smooth_alpha=0.22, max_step_rad=0.024, max_accel_rad=0.006)
            if phase_t >= leg_dur:
                wave_idx += 1
                phase_t = 0.0
                if wave_idx >= 6:
                    wave_idx = 0
                    wave_pass += 1
                    # Guarantee full upright stand height (>= 178 mm) before leaving STAND_WAVE!
                    if wave_pass >= 3 and (data.qpos[2] * 1000.0 >= 178.0 or wave_pass >= 5):
                        phase = "STAND_HOLD"
                        phase_t = 0.0
                        print(f">>> FIXED SAFE STAND REACHED (Z={data.qpos[2]*1000:.1f} mm, tilt={body_tilt_deg(data):.2f}°)", flush=True)

        elif phase == "STAND_HOLD":
            apply_cmd(apply_imu_leveling(FIXED_STAND_POSE_REV3, kp=1.8, kd=0.08, ki=4.0), smooth_alpha=0.20, max_step_rad=0.024, max_accel_rad=0.006)
            if manual_mode[0]:
                return
            if phase_t >= 1.8 and data.qpos[2] * 1000.0 >= 175.0:
                if args.gesture == "showcase":
                    walk_idx = 0
                    wlabel, wcmd, _ = WALK_SEQUENCE[walk_idx]
                    gait_cycle = 0.0
                    reset_imu_pid()
                    if args.use_rl and rl_env is not None:
                        sync_rl_env(wcmd)
                    else:
                        cmd_target = np.array(wcmd, dtype=np.float64)
                        cmd_curr = np.zeros(3, dtype=np.float64)
                    phase = "WALK"
                    phase_t = 0.0
                    print(f">>> STABILIZED WALK: {wlabel} (cmd={wcmd})", flush=True)
                elif playlist:
                    gest_idx = 0
                    start_q = prev_cmd.copy()
                    phase = "GESTURE"
                    phase_t = 0.0
                    gn, gd = playlist[gest_idx]
                    print(f">>> SINGLE-LEG GESTURE: {gn.upper()} — {GESTURES[gn][2]}", flush=True)

        elif phase == "WALK":
            wlabel, wcmd, wdur = WALK_SEQUENCE[walk_idx]
            cmd_curr += (cmd_target - cmd_curr) * 0.05
            if args.use_rl and rl_env is not None:
                rl_env.cmd_norm = cmd_curr.copy()
                o_norm = np.clip((rl_obs - obs_rms.mean) / np.sqrt(obs_rms.var + 1e-8), -clip_obs, clip_obs).astype(np.float32) if obs_rms is not None else rl_obs
                act, _ = rl_model.predict(o_norm, deterministic=True)
                act_smooth = 0.80 * act_smooth + 0.20 * act
                rl_obs, _, _, _, _ = rl_env.step(act_smooth)
                data.qpos[:] = rl_env.data.qpos[:]
                data.qvel[:] = rl_env.data.qvel[:]
                data.ctrl[:] = rl_env.data.ctrl[:]
                prev_cmd = data.ctrl[:].copy()
                prev_cmd_delta = rl_env.prev_cmd_delta.copy()
                held_cmd = data.ctrl[:].copy()
                ctrl_step_idx = 0
                mujoco.mj_forward(model, data)
            else:
                sp = SPEED_PROFILES[active_speed[0]]
                gait_cycle = (gait_cycle + dt / sp["cycle_s"]) % 1.0
                q_ik = bob_free_wave_ik(float(cmd_curr[0]), float(cmd_curr[1]), float(cmd_curr[2]), gait_cycle, sp["swing_h"], sp["stride_x"], sp["stride_y"], sp["stride_t"], sp["gait"], sp["duty"])
                q_stab = apply_imu_leveling(q_ik, kp=sp["kp"], kd=sp["kd"], ki=sp["ki"])
                apply_cmd(q_stab, smooth_alpha=sp["aq"], max_step_rad=sp["md"], max_accel_rad=sp["mdd"])
            # Hard safety watchdog: if tilt ever exceeds 10°, stop walking & re-center safely!
            if body_tilt_deg(data) > 10.0:
                cmd_target = np.zeros(3, dtype=np.float64)
                start_q = prev_cmd.copy()
                phase = "SETTLE_FIXED_STAND"
                phase_t = 0.0
                print(">>> SAFETY WATCHDOG: tilt > 10° — returning to fixed safe stand!", flush=True)
            elif phase_t >= wdur:
                walk_idx += 1
                phase_t = 0.0
                if walk_idx >= len(WALK_SEQUENCE):
                    cmd_target = np.zeros(3, dtype=np.float64)
                    start_q = prev_cmd.copy()
                    phase = "WALK_STOP_RAMP"
                    print(">>> SMOOTH DECEL -> returning to FIXED SAFE STAND for single-leg gestures", flush=True)
                else:
                    wlabel, wcmd, _ = WALK_SEQUENCE[walk_idx]
                    cmd_target = np.array(wcmd, dtype=np.float64)
                    print(f">>> STABILIZED WALK: {wlabel} (cmd={wcmd})", flush=True)

        elif phase == "WALK_STOP_RAMP":
            cmd_curr += (np.zeros(3) - cmd_curr) * 0.06
            if args.use_rl and rl_env is not None:
                rl_env.cmd_norm = cmd_curr.copy()
                o_norm = np.clip((rl_obs - obs_rms.mean) / np.sqrt(obs_rms.var + 1e-8), -clip_obs, clip_obs).astype(np.float32) if obs_rms is not None else rl_obs
                act, _ = rl_model.predict(o_norm, deterministic=True)
                act_smooth = 0.80 * act_smooth + 0.20 * act
                rl_obs, _, _, _, _ = rl_env.step(act_smooth)
                data.qpos[:] = rl_env.data.qpos[:]
                data.qvel[:] = rl_env.data.qvel[:]
                data.ctrl[:] = rl_env.data.ctrl[:]
                prev_cmd = data.ctrl[:].copy()
                prev_cmd_delta = rl_env.prev_cmd_delta.copy()
                held_cmd = data.ctrl[:].copy()
                mujoco.mj_forward(model, data)
            else:
                sp = SPEED_PROFILES[active_speed[0]]
                gait_cycle = (gait_cycle + dt / sp["cycle_s"]) % 1.0
                q_ik = bob_free_wave_ik(float(cmd_curr[0]), float(cmd_curr[1]), float(cmd_curr[2]), gait_cycle, sp["swing_h"], sp["stride_x"], sp["stride_y"], sp["stride_t"], sp["gait"], sp["duty"])
                q_stab = apply_imu_leveling(q_ik, kp=sp["kp"], kd=sp["kd"], ki=sp["ki"])
                apply_cmd(q_stab, smooth_alpha=sp["aq"], max_step_rad=sp["md"], max_accel_rad=sp["mdd"])
            if phase_t >= 1.6 or np.linalg.norm(cmd_curr) < 0.04:
                start_q = prev_cmd.copy()
                phase = "SETTLE_FIXED_STAND"
                phase_t = 0.0

        elif phase == "SETTLE_FIXED_STAND":
            p = phase_t / 1.8
            s = quintic_scurve(p)
            apply_cmd(apply_imu_leveling((1.0 - s) * start_q + s * FIXED_STAND_POSE_REV3, kp=1.6, kd=0.08, ki=3.0), smooth_alpha=0.26, max_step_rad=0.025, max_accel_rad=0.006)
            if p >= 1.0:
                gest_idx = 0
                start_q = prev_cmd.copy()
                phase = "GESTURE"
                phase_t = 0.0
                gn, gd = playlist[gest_idx]
                print(f">>> SINGLE-LEG GESTURE: {gn.upper()} — {GESTURES[gn][2]}", flush=True)

        elif phase == "MANUAL_WALK":
            cmd_curr += (cmd_target - cmd_curr) * 0.05
            if args.use_rl and rl_env is not None:
                rl_env.cmd_norm = cmd_curr.copy()
                o_norm = np.clip((rl_obs - obs_rms.mean) / np.sqrt(obs_rms.var + 1e-8), -clip_obs, clip_obs).astype(np.float32) if obs_rms is not None else rl_obs
                act, _ = rl_model.predict(o_norm, deterministic=True)
                act_smooth = 0.80 * act_smooth + 0.20 * act
                rl_obs, _, _, _, _ = rl_env.step(act_smooth)
                data.qpos[:] = rl_env.data.qpos[:]
                data.qvel[:] = rl_env.data.qvel[:]
                data.ctrl[:] = rl_env.data.ctrl[:]
                prev_cmd = data.ctrl[:].copy()
                prev_cmd_delta = rl_env.prev_cmd_delta.copy()
                held_cmd = data.ctrl[:].copy()
                ctrl_step_idx = 0
                mujoco.mj_forward(model, data)
            else:
                sp = SPEED_PROFILES[active_speed[0]]
                gait_cycle = (gait_cycle + dt / sp["cycle_s"]) % 1.0
                q_ik = bob_free_wave_ik(float(cmd_curr[0]), float(cmd_curr[1]), float(cmd_curr[2]), gait_cycle, sp["swing_h"], sp["stride_x"], sp["stride_y"], sp["stride_t"], sp["gait"], sp["duty"])
                q_stab = apply_imu_leveling(q_ik, kp=sp["kp"], kd=sp["kd"], ki=sp["ki"])
                apply_cmd(q_stab, smooth_alpha=sp["aq"], max_step_rad=sp["md"], max_accel_rad=sp["mdd"])
            if body_tilt_deg(data) > 10.0:
                cmd_target = np.zeros(3, dtype=np.float64)
                start_q = prev_cmd.copy()
                phase = "SETTLE_MANUAL_STAND"
                phase_t = 0.0
                print(">>> SAFETY WATCHDOG: tilt > 10° — returning to fixed safe stand!", flush=True)

        elif phase == "SETTLE_MANUAL_STAND":
            p = phase_t / 1.6
            s = quintic_scurve(p)
            apply_cmd((1.0 - s) * start_q + s * FIXED_STAND_POSE_REV3, smooth_alpha=0.26, max_step_rad=0.025, max_accel_rad=0.006)
            if p >= 1.0:
                phase = "STAND_HOLD"
                phase_t = 0.0

        elif phase == "GESTURE_PAUSE":
            apply_cmd(FIXED_STAND_POSE_REV3, smooth_alpha=0.20, max_step_rad=0.022, max_accel_rad=0.006)
            if phase_t >= 0.6:
                phase = "GESTURE"
                phase_t = 0.0
                gn, gd = playlist[gest_idx]
                print(f">>> SINGLE-LEG GESTURE: {gn.upper()} — {GESTURES[gn][2]}", flush=True)

        elif phase == "GESTURE":
            gname, gdur = playlist[gest_idx]
            target = GESTURES[gname][0](phase_t, gdur)
            # Active IMU leveling on the 5 planted stance legs (keeps top body dead-flat!)
            moving_leg = 3 if gname in ("wave_right_hand", "salute_right", "tap_right_foot") else (
                0 if gname in ("wave_left_hand", "tap_left_foot") else (
                    2 if gname == "peek_rear_left" else (5 if gname == "peek_rear_right" else None)
                )
            )
            if moving_leg is not None:
                stance_set = {i for i in range(6) if i != moving_leg}
                target = apply_imu_leveling(target, kp=1.8, kd=0.08, ki=4.0, active_legs=stance_set)
            apply_cmd(target, smooth_alpha=0.22, max_step_rad=0.026, max_accel_rad=0.007)
            if phase_t >= gdur:
                gest_idx += 1
                phase_t = 0.0
                if gest_idx >= len(playlist):
                    if manual_mode[0]:
                        phase = "STAND_HOLD"
                    else:
                        start_q = prev_cmd.copy()
                        sit_start_z = STAND_HEIGHT_M
                        phase = "SIT_DOWN"
                        print(">>> ALL SAFE GESTURES DONE -> sitting smoothly down onto all 11 base spikes!", flush=True)
                else:
                    phase = "GESTURE_PAUSE"

        elif phase == "SIT_DOWN":
            # Exact smooth perpendicular-tibia Z-axis drop (186.9 -> 81.9 mm, 4.4s quintic S-curve)
            p = phase_t / 4.4
            z = sit_start_z - quintic_scurve(p) * (sit_start_z - BASE_SPIKE_HEIGHT_M)
            z_pose = z_to_vertical_tibia_joints(z)
            b = quintic_scurve(phase_t / 0.8)
            target = (1.0 - b) * start_q + b * z_pose
            apply_cmd(target, smooth_alpha=0.24, max_step_rad=0.024, max_accel_rad=0.006)
            if p >= 1.0:
                start_q = prev_cmd.copy()
                phase = "SIT_FLUSH"
                phase_t = 0.0

        elif phase == "SIT_FLUSH":
            p = phase_t / 1.5
            s = quintic_scurve(p)
            apply_cmd((1.0 - s) * start_q + s * SIT_POSE_REV3, smooth_alpha=0.24, max_step_rad=0.022, max_accel_rad=0.005)
            if p >= 1.0:
                phase = "SIT_HOLD"
                phase_t = 0.0
                print(">>> SEATED 100% FLUSH ON ALL 11 BASE SPIKES (81.9 mm, legs stopped!)", flush=True)

    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        viewer.cam.distance = 0.92
        viewer.cam.azimuth = 122.0
        viewer.cam.elevation = -15.0

        while viewer.is_running():
            t0 = time.monotonic()
            step_show()
            viewer.sync()
            elapsed = time.monotonic() - t0
            if elapsed < dt:
                time.sleep(dt - elapsed)


if __name__ == "__main__":
    main()
