# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Record Crisp HD (1280x720 @ 25 FPS) MuJoCo Videos WITH Full Live Real-Robot Parameter HUD!

Videos generated in ../videos/ (relative to mujoco_rl/):
  1. 01_sit_stand_teleop_full.mp4     — Sit(81.9mm) -> Stand(184.6mm) -> I/Fwd ,/Back J/RotL L/RotR U/StrafeL O/StrafeR -> Sit(81.9mm)
  2. 02_seated_gestures_showcase.mp4  — All 12 adorable seated-on-base-spikes gestures!
  3. 03_combined_complete_demo.mp4    — Combined full highlight reel (01 + 02)

Every single frame displays a crisp translucent HUD overlay with:
  - Phase / Gesture Name, Description, Progress Bar
  - Real Robot Specs (4.50 kg, 18x RDS3115 MG, 1.471 N*m, 270° Tibia, 180° RL/RR)
  - Live Base Z (mm), Spike Clearance (mm), Body Tilt (°), Tibia Tilt (°), Stance/6, Max Torque (N*m), Joule Heat (W)
  - Live 18-joint table: Deg (REV 3.0), LSC-32 PWM (us), ADS1115 Encoder (V)
"""

import math
import os
import pickle
import imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from stable_baselines3 import PPO

from encoder_sim import ADS1115EncoderSim
from gestures_library import FIXED_STAND_POSE_REV3, clamp_safe
from hardware_params import (
    FOOT_BALL_RADIUS,
    LEGS,
    LEGACY_TO_SERVO_ID,
    REV3_JOINTS,
    REV3_TO_LEGACY,
    THERMAL_KT_NM_PER_A,
    THERMAL_R_ARMATURE_OHM,
    rad_to_lsc_pw,
)
from hexapod_env import HexapodSpiderEnv
from seated_gestures_library import SEATED_GESTURES, SEATED_SHOWCASE_ORDER, clamp_seat_safe
from sit_stand_controller import (
    BASE_SPIKE_HEIGHT_M,
    SIT_POSE_REV3,
    STAND_HEIGHT_M,
    quintic_scurve,
    z_to_vertical_tibia_joints,
)

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DIR = os.path.abspath(os.path.join(HERE, "..", "videos"))
W, H = 1280, 720
FPS = 25
WAVE_ORDER = [0, 4, 2, 3, 1, 5]


def _load_font(size: int, bold: bool = False):
    candidates = [
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if bold else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    for path in candidates:
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


FONT_TITLE = _load_font(20, bold=True)
FONT_SUB = _load_font(14, bold=False)
FONT_MONO = _load_font(13, bold=False)
FONT_MONO_B = _load_font(13, bold=True)


def body_tilt_deg(data) -> float:
    w, x, y, z = data.qpos[3:7]
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


def tibia_tilt_deg(model, data) -> float:
    tilts = []
    for leg in LEGS:
        tid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_tibia_link")
        tdir = data.xmat[tid].reshape(3, 3)[:, 0]
        tilts.append(math.degrees(math.acos(max(-1.0, min(1.0, -tdir[2])))))
    return float(np.mean(tilts))


def spike_z_mm(model, data) -> float:
    zs = []
    for sname in ("fl", "fr", "ml", "mr", "rl", "rr", "ctr"):
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"base_spike_{sname}_col")
        zs.append((float(data.geom_xpos[gid][2]) - 0.004) * 1000.0)
    return float(np.min(zs))


def stance_count(model, data) -> int:
    n = 0
    for leg in LEGS:
        bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{leg}_foot_ball_link")
        if (float(data.xpos[bid][2]) - FOOT_BALL_RADIUS) < 0.008:
            n += 1
    return n


def draw_hud(frame_rgb: np.ndarray, model, data, enc_sim: ADS1115EncoderSim, title: str, subtitle: str, prog: float, cmd_str: str) -> np.ndarray:
    img = Image.fromarray(frame_rgb).convert("RGBA")
    ov = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(ov)

    # Top banner
    d.rounded_rectangle([14, 12, W - 14, 80], radius=10, fill=(12, 18, 30, 200), outline=(245, 199, 64, 180), width=2)
    d.text((28, 20), title, font=FONT_TITLE, fill=(245, 205, 80, 255))
    d.text((28, 48), subtitle, font=FONT_SUB, fill=(215, 226, 240, 255))
    d.text((W - 355, 24), "SPIDER HEXAPOD REV 3.0  |  MuJoCo", font=FONT_MONO_B, fill=(120, 210, 255, 255))
    d.text((W - 355, 46), "4.50kg | 18x RDS3115 | 270° Tibia | 10Hz", font=FONT_MONO, fill=(180, 195, 215, 255))

    # Progress bar along bottom of top banner
    bx0, bx1, by = 28, W - 28, 72
    d.rectangle([bx0, by, bx1, by + 4], fill=(45, 55, 75, 220))
    d.rectangle([bx0, by, bx0 + int((bx1 - bx0) * max(0.0, min(1.0, prog))), by + 4], fill=(80, 220, 140, 255))

    # Left panel: Real-time Physics & Safety Parameters
    d.rounded_rectangle([14, 96, 366, 326], radius=10, fill=(12, 18, 30, 190), outline=(90, 140, 200, 150), width=1)
    bz = float(data.qpos[2]) * 1000.0
    sz = spike_z_mm(model, data)
    bt = body_tilt_deg(data)
    tt = tibia_tilt_deg(model, data)
    ns = stance_count(model, data)
    frc = data.actuator_force.copy()
    max_tau = float(np.max(np.abs(frc)))
    watts = float(np.sum(((frc / THERMAL_KT_NM_PER_A) ** 2) * THERMAL_R_ARMATURE_OHM))

    rows = [
        ("CMD / MODE",    cmd_str,                          (255, 225, 110, 255)),
        ("BASE HEIGHT",   f"{bz:6.1f} mm",                  (130, 235, 180, 255)),
        ("SPIKE CLEAR",   f"{sz:+6.1f} mm",                 (130, 215, 255, 255)),
        ("BODY TILT",     f"{bt:6.2f} deg",                 (130, 235, 180, 255) if bt < 5 else (255, 180, 90, 255)),
        ("TIBIA TILT",    f"{tt:6.2f} deg",                 (130, 235, 180, 255) if tt < 6 else (230, 210, 130, 255)),
        ("STANCE LEGS",   f"{ns} / 6 planted",              (220, 230, 245, 255)),
        ("PEAK TORQUE",   f"{max_tau:5.3f} / 1.471 N*m",    (255, 210, 120, 255) if max_tau > 1.35 else (130, 235, 180, 255)),
        ("JOULE HEAT",    f"{watts:5.2f} W (I^2*Ra)",       (180, 220, 255, 255)),
        ("LSC-32 / ADC",  "9600bps 61B | ADS1115 20Hz",     (180, 195, 215, 255)),
    ]
    d.text((26, 105), "LIVE HARDWARE & SAFETY TELEMETRY", font=FONT_MONO_B, fill=(120, 200, 255, 255))
    y = 128
    for k, v, col in rows:
        d.text((26, y), f"{k:<12}", font=FONT_MONO, fill=(165, 180, 200, 255))
        d.text((140, y), v, font=FONT_MONO_B, fill=col)
        y += 21

    # Right panel: 18-Joint Angles (deg), LSC-32 PWM (us), ADS1115 Voltage (V)
    d.rounded_rectangle([W - 458, 96, W - 14, 294], radius=10, fill=(12, 18, 30, 190), outline=(90, 140, 200, 150), width=1)
    d.text((W - 446, 105), "LEG   COXA(°/us)   FEMUR(°/us)  TIBIA(°/us)   ADC(V)", font=FONT_MONO_B, fill=(120, 200, 255, 255))
    enc_sim.read(data.qpos[7:].copy(), data.time, force=True)
    volts = enc_sim.last_voltages
    y = 130
    for li, leg in enumerate(LEGS):
        idx = li * 3
        c_deg, f_deg, t_deg = [math.degrees(float(data.qpos[7 + idx + k])) for k in range(3)]
        c_old, c_s = REV3_TO_LEGACY[REV3_JOINTS[idx + 0]]
        f_old, f_s = REV3_TO_LEGACY[REV3_JOINTS[idx + 1]]
        t_old, t_s = REV3_TO_LEGACY[REV3_JOINTS[idx + 2]]
        c_pw = rad_to_lsc_pw(data.qpos[7 + idx + 0] * c_s, c_old, full_270_tibia=True)
        f_pw = rad_to_lsc_pw(data.qpos[7 + idx + 1] * f_s, f_old, full_270_tibia=True)
        t_pw = rad_to_lsc_pw(data.qpos[7 + idx + 2] * t_s, t_old, full_270_tibia=True)
        tag = "*" if leg in ("rl", "rr") else " "
        line = f"{leg.upper()}{tag} {c_deg:+5.1f}/{c_pw:4d} {f_deg:+5.1f}/{f_pw:4d} {t_deg:+6.1f}/{t_pw:4d}  {volts[idx+2]:4.2f}V"
        d.text((W - 446, y), line, font=FONT_MONO, fill=(225, 232, 242, 255))
        y += 23
    d.text((W - 446, y + 6), "* RL/RR femurs = 180° (ID 1, 29) | All tibias = 270°", font=FONT_MONO, fill=(245, 200, 90, 255))

    # Bottom footer strip
    d.rounded_rectangle([14, H - 40, W - 14, H - 10], radius=7, fill=(12, 18, 30, 185))
    d.text((26, H - 33), "Real Limits: Coxa ±20° | Femur 270° [-57,+69]° / 180° [-52,+52]° | Tibia 270° [-14,+135]° (500-2500us) | Slew ≤0.20 rad/tick | mu=1.8", font=FONT_MONO, fill=(185, 200, 220, 255))

    return np.array(Image.alpha_composite(img, ov).convert("RGB"))


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    xml = os.path.join(HERE, "assets", "hexapod_spider_rev3_field.xml")
    model = mujoco.MjModel.from_xml_path(xml)
    data = mujoco.MjData(model)
    dt = 0.02
    substeps = max(1, int(round(dt / model.opt.timestep)))

    renderer = mujoco.Renderer(model, height=H, width=W)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    cam.distance = 0.94
    cam.azimuth = 122.0
    cam.elevation = -16.0

    enc_sim = ADS1115EncoderSim(enabled=True, poll_hz=20.0)
    enc_sim.reset(SIT_POSE_REV3.copy(), 0.0, randomize_bias=False)

    # Load RL model for Video 1
    rl_env = HexapodSpiderEnv(xml_path=xml, action_mode="residual_ik", movement_mode="stand", episode_seconds=3600.0, use_governor_limits=True, use_encoder_feedback=True, use_lsc32_rate_limit=True, domain_rand=False)
    rl_model = PPO.load(os.path.join(HERE, "pretrained", "omni_rev3_v2", "best_model.zip"), device="cpu")
    vn = pickle.load(open(os.path.join(HERE, "pretrained", "omni_rev3_v2", "vecnormalize.pkl"), "rb"))

    def render_hud(title, sub, prog, cmd_str):
        renderer.update_scene(data, camera=cam)
        return draw_hud(renderer.render(), model, data, enc_sim, title, sub, prog, cmd_str)

    # ------------------------------------------------------------------
    # VIDEO 1: Sit -> Stand -> Teleop Walk (i , j l u o) -> Sit
    # ------------------------------------------------------------------
    v1_frames = []
    prev_cmd = SIT_POSE_REV3.copy()
    step_k = 0

    def step_sit_stand(target, title, sub, prog, cmd_str, seat_mode=False):
        nonlocal prev_cmd, step_k
        safe = clamp_seat_safe(target, prev_cmd) if seat_mode else clamp_safe(target, prev_cmd)
        prev_cmd = safe
        data.ctrl[:] = safe
        for _ in range(substeps):
            mujoco.mj_step(model, data)
        if step_k % 2 == 0:
            v1_frames.append(render_hud(title, sub, prog, cmd_str))
        step_k += 1

    print("[record] Video 1: Sit -> Stand -> i/,/j/l/u/o -> Sit ...", flush=True)
    mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "sit"))
    data.ctrl[:] = SIT_POSE_REV3.copy(); prev_cmd = SIT_POSE_REV3.copy(); mujoco.mj_forward(model, data)

    for k in range(60):
        step_sit_stand(SIT_POSE_REV3, "1. SEATED ON BASE SPIKES", "All 7 conical landing spikes flush @ 81.9 mm | Legs stopped", k / 60.0, "SIT_HOLD", seat_mode=True)
    for k in range(110):
        z = BASE_SPIKE_HEIGHT_M + quintic_scurve(k / 109.0) * (0.149 - BASE_SPIKE_HEIGHT_M)
        step_sit_stand(z_to_vertical_tibia_joints(z), "2. STANDING UP (Z-AXIS)", "270° tibia vertical (femur + tibia = 90°) | Smooth quintic ramp", k / 109.0, "STAND_LIFT", seat_mode=True)
    for wp in range(3):
        pz = (0.155, 0.175, STAND_HEIGHT_M)[wp]
        tq = z_to_vertical_tibia_joints(pz)
        for li_i, act in enumerate(WAVE_ORDER):
            for k in range(11):
                sw = math.sin((k / 10.0) * math.pi)
                c = tq.copy(); c[act * 3 + 1] -= math.radians(24.0) * sw; c[act * 3 + 2] += math.radians(8.0) * sw
                step_sit_stand(c, "2. STANDING UP (5/6 PENTAPOD)", f"Stress-free climb pass {wp+1}/3 -> target 186.9 mm", (wp * 6 + li_i) / 18.0, "STAND_WAVE")
    for k in range(45):
        step_sit_stand(FIXED_STAND_POSE_REV3, "3. FIXED SAFE STAND", "coxa=0° | femur=+25° | tibia=+65° | Ready for teleop", k / 45.0, "STAND_HOLD")

    walk_list = [
        ("FORWARD (key: i)",      [ 1.0,  0.0,  0.0], 110),
        ("BACKWARD (key: ,)",     [-1.0,  0.0,  0.0], 110),
        ("ROTATE LEFT (key: j)",  [ 0.0,  0.0,  1.0], 110),
        ("ROTATE RIGHT (key: l)", [ 0.0,  0.0, -1.0], 110),
        ("STRAFE LEFT (key: u)",  [ 0.0,  1.0,  0.0], 110),
        ("STRAFE RIGHT (key: o)", [ 0.0, -1.0,  0.0], 110),
    ]
    rl_env.data.qpos[:] = data.qpos[:]; rl_env.data.qvel[:] = data.qvel[:]; rl_env.data.ctrl[:] = data.ctrl[:]
    rl_env.prev_action = np.zeros(18); rl_env.prev_cmd_angles = data.ctrl[:].copy(); rl_env.gait_cycle = 0.0
    mujoco.mj_forward(rl_env.model, rl_env.data)
    rl_env.curr_enc_angles = rl_env.encoder_sim.reset(data.qpos[7:].copy(), rl_env.data.time, randomize_bias=False)
    rl_env.prev_enc_angles = rl_env.curr_enc_angles.copy()
    obs = rl_env._get_obs()
    for wl, wc, nst in walk_list:
        rl_env.cmd_norm = np.array(wc, dtype=np.float64)
        for k in range(nst):
            on = np.clip((obs - vn.obs_rms.mean) / np.sqrt(vn.obs_rms.var + 1e-8), -vn.clip_obs, vn.clip_obs).astype(np.float32)
            act, _ = rl_model.predict(on, deterministic=True)
            obs, _, _, _, _ = rl_env.step(act)
            data.qpos[:] = rl_env.data.qpos[:]; data.qvel[:] = rl_env.data.qvel[:]; data.ctrl[:] = rl_env.data.ctrl[:]
            prev_cmd = data.ctrl[:].copy()
            mujoco.mj_forward(model, data)
            if k % 2 == 0:
                v1_frames.append(render_hud(f"4. RL TELEOP: {wl}", "Trained PPO omni policy | 20Hz ADS1115 feedback | 10Hz LSC-32", k / nst, f"vx={wc[0]:+.0f} vy={wc[1]:+.0f} wz={wc[2]:+.0f}"))

    sq = prev_cmd.copy()
    for k in range(60):
        s = quintic_scurve(k / 59.0)
        step_sit_stand((1.0 - s) * sq + s * FIXED_STAND_POSE_REV3, "5. SETTLING TO FIXED STAND", "Stopping momentum & aligning tibias perpendicular", k / 59.0, "SETTLE")
    for k in range(130):
        z = STAND_HEIGHT_M - quintic_scurve(k / 129.0) * (STAND_HEIGHT_M - BASE_SPIKE_HEIGHT_M)
        step_sit_stand(z_to_vertical_tibia_joints(z), "6. SITTING DOWN (Z-AXIS)", "270° tibia vertical (186.9 -> 81.9 mm) | Smooth quintic drop", k / 129.0, "SIT_DOWN", seat_mode=True)
    for k in range(55):
        step_sit_stand(SIT_POSE_REV3, "7. SEATED FLUSH ON SPIKES", "Base = 81.9 mm | Tilt = 0.00° | Legs stopped cleanly!", k / 55.0, "SIT_HOLD", seat_mode=True)

    p1 = os.path.join(OUT_DIR, "01_sit_stand_teleop_full.mp4")
    imageio.mimsave(p1, v1_frames, fps=FPS)
    print(f"[record] Saved {p1} ({len(v1_frames)} frames, {len(v1_frames)/FPS:.1f}s)", flush=True)

    # ------------------------------------------------------------------
    # VIDEO 2: All 12 Cute SEATED-ON-BASE-SPIKES Gestures!
    # ------------------------------------------------------------------
    v2_frames = []
    cam.distance = 0.78; cam.azimuth = 126.0; cam.elevation = -14.0
    mujoco.mj_resetDataKeyframe(model, data, mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "sit"))
    data.ctrl[:] = SIT_POSE_REV3.copy(); prev_cmd = SIT_POSE_REV3.copy(); mujoco.mj_forward(model, data)
    step_k = 0
    print("[record] Video 2: All 12 seated-on-spikes gestures ...", flush=True)

    for gi, gname in enumerate(SEATED_SHOWCASE_ORDER):
        fn, gdur, gdesc = SEATED_GESTURES[gname]
        nst = int(round(gdur / dt))
        for k in range(nst):
            safe = clamp_seat_safe(fn(k * dt, gdur), prev_cmd)
            prev_cmd = safe
            data.ctrl[:] = safe
            for _ in range(substeps):
                mujoco.mj_step(model, data)
            if step_k % 2 == 0:
                v2_frames.append(render_hud(
                    f"SEATED GESTURE {gi+1}/12: {gname.upper()}",
                    f"{gdesc}  (Base spikes flush @ 81.9 mm)",
                    (gi + k / nst) / len(SEATED_SHOWCASE_ORDER),
                    gname,
                ))
            step_k += 1
        # Brief cozy seated pause between gestures
        for k in range(16):
            data.ctrl[:] = SIT_POSE_REV3
            prev_cmd = SIT_POSE_REV3.copy()
            for _ in range(substeps):
                mujoco.mj_step(model, data)
            if step_k % 2 == 0:
                v2_frames.append(render_hud("SEATED REST ON BASE SPIKES", "Transitioning to next seated gesture...", (gi + 1) / len(SEATED_SHOWCASE_ORDER), "SIT_HOLD"))
            step_k += 1

    p2 = os.path.join(OUT_DIR, "02_seated_gestures_showcase.mp4")
    imageio.mimsave(p2, v2_frames, fps=FPS)
    print(f"[record] Saved {p2} ({len(v2_frames)} frames, {len(v2_frames)/FPS:.1f}s)", flush=True)

    # ------------------------------------------------------------------
    # VIDEO 3: Combined Complete Highlight Reel (01 + 02)
    # ------------------------------------------------------------------
    p3 = os.path.join(OUT_DIR, "03_combined_complete_demo.mp4")
    imageio.mimsave(p3, v1_frames + v2_frames, fps=FPS)
    print(f"[record] Saved {p3} ({len(v1_frames)+len(v2_frames)} frames, {(len(v1_frames)+len(v2_frames))/FPS:.1f}s)", flush=True)

    renderer.close()


if __name__ == "__main__":
    main()
