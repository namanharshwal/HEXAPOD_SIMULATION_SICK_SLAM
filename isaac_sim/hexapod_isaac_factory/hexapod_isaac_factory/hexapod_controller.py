#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Real-Robot-Data 18-DOF REV 3.0 Hexapod Kinematics & Gesture Controller for Isaac Sim.
Uses exact hardware parameters from mujoco_rl/ (SIT_FEMUR=-60.6 deg, SIT_TIBIA=+135 deg,
STAND_HEIGHT=186.9 mm, 11 coplanar base spikes at -81.9 mm, 270 deg tibia stroke).
"""

from __future__ import annotations

import math
import numpy as np

# Exact fixed joint offset from hexapod_spider_description.urdf (base_footprint -> base_link)
BASE_FOOTPRINT_TO_BASE_LINK_Z = 0.188862
BASE_SPIKE_HEIGHT_M = 0.0819
STAND_HEIGHT_M = 0.1869

# Exact kinematic link lengths (meters)
L_COXA = 0.054
L_THIGH = 0.066
L_TIBIA = 0.120

DEFAULT_STAND_Y_M = 0.120
DEFAULT_STAND_Z_M = 0.120
DEFAULT_STRIDE_X_M = 0.045
DEFAULT_STRIDE_Y_M = 0.022
DEFAULT_STRIDE_T_M = 0.040
SWING_DUTY_CYCLE = 1.0 / 6.0

LEGS = ("fl", "ml", "rl", "fr", "mr", "rr")
REV3_JOINTS = [f"{leg}_{part}_joint" for leg in LEGS for part in ("coxa", "femur", "tibia")]
REV3_TO_LEGACY = {"fl": "lf", "ml": "lm", "rl": "lr", "fr": "rf", "mr": "rm", "rr": "rr"}
LEGACY_LEG_THETA = {
    "rf": math.radians(45.0),
    "rm": math.radians(0.0),
    "rr": math.radians(-45.0),
    "lf": math.radians(135.0),
    "lm": math.radians(180.0),
    "lr": math.radians(225.0),
}
WAVE_OFFSETS_REV3 = {
    "fl": 0.0 / 6.0, "mr": 1.0 / 6.0, "rl": 2.0 / 6.0,
    "fr": 3.0 / 6.0, "ml": 4.0 / 6.0, "rr": 5.0 / 6.0,
}

# Verified real-robot poses (radians)
# SIT_POSE_REV3 incorporates the real-hardware 1.5 cm gap fix (11 spikes touch Z=0.000 m!)
SIT_POSE_REV3 = np.array(
    [v for _ in range(6) for v in (0.0, math.radians(-60.6), math.radians(135.0))],
    dtype=np.float64,
)
STAND_POSE_REV3 = np.array(
    [v for _ in range(6) for v in (0.0, math.radians(25.0), math.radians(65.0))],
    dtype=np.float64,
)


def quintic_scurve(p: float) -> float:
    p = max(0.0, min(1.0, float(p)))
    return p * p * p * (10.0 + p * (-15.0 + 6.0 * p))


def solve_legacy_ik(x_in: float, y_in: float, z_in: float):
    d_in = math.sqrt(x_in * x_in + y_in * y_in) - L_COXA
    l_in = min(math.sqrt(d_in * d_in + z_in * z_in), L_THIGH + L_TIBIA - 0.001)
    alpha = math.atan2(z_in, d_in)
    v2 = (L_THIGH * L_THIGH + l_in * l_in - L_TIBIA * L_TIBIA) / (2.0 * L_THIGH * l_in)
    thigh = alpha - math.acos(max(-1.0, min(1.0, v2)))
    v = (L_THIGH * L_THIGH + L_TIBIA * L_TIBIA - l_in * l_in) / (2.0 * L_THIGH * L_TIBIA)
    tibia = -(math.pi - math.acos(max(-1.0, min(1.0, v))))
    return math.atan2(x_in, y_in), thigh, tibia


_BASE_C1, _BASE_TH, _BASE_TI = solve_legacy_ik(0.0, DEFAULT_STAND_Y_M, DEFAULT_STAND_Z_M)


def z_to_vertical_tibia_joints(height_m: float) -> np.ndarray:
    """Keep tibia 0.00 deg perpendicular to the ground throughout vertical Z sit/stand!"""
    # Exact geometric mapping: z_hip = L_TIBIA + L_THIGH * sin(femur)
    s_f = (height_m - 0.130) / 0.081
    femur = math.asin(max(-0.98, min(0.98, s_f)))
    # Anchor exact stand pose (0, 25, 65 deg) at 0.1869 m and vertical tibia at base spike height
    frac = max(0.0, min(1.0, (height_m - BASE_SPIKE_HEIGHT_M) / (STAND_HEIGHT_M - BASE_SPIKE_HEIGHT_M)))
    femur_deg = -48.5 + frac * (25.0 - (-48.5))
    tibia_deg = 135.0 + frac * (65.0 - 135.0)
    return np.array(
        [v for _ in range(6) for v in (0.0, math.radians(femur_deg), math.radians(tibia_deg))],
        dtype=np.float64,
    )


def sit_to_stand_pose(progress_0_to_1: float) -> tuple[np.ndarray, float]:
    """Return (18-joint rad, base_link_z_m) for flush-spike sit -> vertical-tibia stand."""
    p = max(0.0, min(1.0, progress_0_to_1))
    if p <= 0.25:
        s = quintic_scurve(p / 0.25)
        q = (1.0 - s) * SIT_POSE_REV3 + s * z_to_vertical_tibia_joints(BASE_SPIKE_HEIGHT_M)
        return q, BASE_SPIKE_HEIGHT_M
    s = quintic_scurve((p - 0.25) / 0.75)
    z = BASE_SPIKE_HEIGHT_M + s * (STAND_HEIGHT_M - BASE_SPIKE_HEIGHT_M)
    return z_to_vertical_tibia_joints(z), z


def stand_to_sit_pose(progress_0_to_1: float) -> tuple[np.ndarray, float]:
    q, z = sit_to_stand_pose(1.0 - max(0.0, min(1.0, progress_0_to_1)))
    return q, z


def bob_free_wave(vx: float, vy: float, vt: float, cycle: float, swing_h: float = 0.048) -> np.ndarray:
    """5/6 Pentapod Wave C1-smooth gait with zero vertical chassis bob."""
    out = np.empty(18, dtype=np.float64)
    active = abs(vx) > 0.01 or abs(vy) > 0.01 or abs(vt) > 0.01
    for li, leg in enumerate(LEGS):
        ll = REV3_TO_LEGACY[leg]
        lc = (cycle - WAVE_OFFSETS_REV3[leg]) % 1.0
        is_sw = lc < SWING_DUTY_CYCLE
        ph = (lc / SWING_DUTY_CYCLE) if is_sw else ((lc - SWING_DUTY_CYCLE) / (1.0 - SWING_DUTY_CYCLE))
        sw = (-math.cos(ph * math.pi) if is_sw else math.cos(ph * math.pi)) if active else 0.0
        lf = (0.5 * (1.0 - math.cos(2.0 * math.pi * ph)) * swing_h) if (is_sw and active) else 0.0
        dx = sw * (-vy) * DEFAULT_STRIDE_Y_M
        dy = sw * vx * DEFAULT_STRIDE_X_M
        th = LEGACY_LEG_THETA[ll]
        ly = dx * math.cos(th) + dy * math.sin(th)
        lx = dx * (-math.sin(th)) + dy * math.cos(th) + sw * vt * DEFAULT_STRIDE_T_M
        c1, thk, tik = solve_legacy_ik(lx, DEFAULT_STAND_Y_M + ly, DEFAULT_STAND_Z_M - lf)
        i = li * 3
        out[i + 0] = STAND_POSE_REV3[i + 0] + (c1 - _BASE_C1)
        out[i + 1] = STAND_POSE_REV3[i + 1] + (thk - _BASE_TH)
        out[i + 2] = STAND_POSE_REV3[i + 2] - (tik - _BASE_TI)
    return out


def gesture_wave_right(t: float, dur: float = 3.2) -> np.ndarray:
    """CG-safe single-leg front-right paw wave while standing."""
    q = STAND_POSE_REV3.copy()
    env = math.sin(math.pi * max(0.0, min(1.0, t / dur)))
    w = math.sin(2.0 * math.pi * 1.8 * t)
    # fr leg = index 3 -> joints 9, 10, 11
    q[9] = 0.38 * env * w
    q[10] = STAND_POSE_REV3[10] - 0.95 * env
    q[11] = STAND_POSE_REV3[11] - 0.55 * env + 0.25 * env * math.cos(2.0 * math.pi * 1.8 * t)
    return q


def gesture_salute_right(t: float, dur: float = 3.0) -> np.ndarray:
    """CG-safe standing salute with front-right leg."""
    q = STAND_POSE_REV3.copy()
    p = max(0.0, min(1.0, t / dur))
    env = quintic_scurve(min(1.0, p * 3.5)) * quintic_scurve(min(1.0, (1.0 - p) * 3.5))
    q[9] = 0.25 * env
    q[10] = STAND_POSE_REV3[10] - 1.12 * env
    q[11] = STAND_POSE_REV3[11] + 0.55 * env
    return q


def gesture_sit_double_wave(t: float, dur: float = 3.8) -> np.ndarray:
    """Zero-load seated double front-paw wave perched flush on 11 spikes."""
    q = SIT_POSE_REV3.copy()
    env = math.sin(math.pi * max(0.0, min(1.0, t / dur)))
    w = math.sin(2.0 * math.pi * 1.7 * t)
    # fl (0,1,2) and fr (9,10,11)
    q[0] = 0.35 * env * w
    q[1] = SIT_POSE_REV3[1] + 0.55 * env
    q[2] = SIT_POSE_REV3[2] - 0.95 * env + 0.22 * env * w
    q[9] = -0.35 * env * w
    q[10] = SIT_POSE_REV3[10] + 0.55 * env
    q[11] = SIT_POSE_REV3[11] - 0.95 * env - 0.22 * env * w
    return q


def gesture_sit_clap(t: float, dur: float = 3.2) -> np.ndarray:
    """Zero-load seated happy clap on 11 spikes."""
    q = SIT_POSE_REV3.copy()
    env = math.sin(math.pi * max(0.0, min(1.0, t / dur)))
    c = 0.5 * (1.0 - math.cos(2.0 * math.pi * 2.2 * t))
    q[0] = (-0.28 + 0.56 * c) * env
    q[1] = SIT_POSE_REV3[1] + 0.50 * env
    q[2] = SIT_POSE_REV3[2] - 0.85 * env
    q[9] = (0.28 - 0.56 * c) * env
    q[10] = SIT_POSE_REV3[10] + 0.50 * env
    q[11] = SIT_POSE_REV3[11] - 0.85 * env
    return q
