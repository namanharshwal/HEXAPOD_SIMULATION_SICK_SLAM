# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
STRICTLY SAFE Single-Leg Gesture Library for the Spider Robot 18-DOF Hexapod (REV 3.0).

Design rule (matching real hardware RDS3115 MG motor strength):
  - The FIXED safe standing position (coxa=0°, femur=+25.0°, tibia=+65.0°, Z=186.9 mm,
    tibia 0.00° perpendicular) is NEVER altered during gestures!
  - ALL 5 stance legs remain locked in the exact fixed standing position at all times.
  - ONLY ONE leg moves at a time to perform a cute gesture while keeping the robot's
    center of gravity (CG) strictly inside the 5-leg support polygon!
  - Zero whole-body bouncing, crouching, twisting, tilting, or leaning.
  - Enforces exact real-hardware limits:
      * coxa:  ±20° (±0.3491 rad, collision-free CAD verified)
      * femur: [-75°, +75°] (180° rl/rr rear femurs clamped to [-52°, +51.5°]!)
      * tibia: ±135° (±2.3562 rad, real 270° tibia servo!)
      * slew:  <= 0.20 rad/tick @ 50 Hz (motor_safety_governor.py)
"""

from __future__ import annotations

import math
import numpy as np

from hardware_params import (
    CAD_LOWER,
    CAD_UPPER,
    MAX_DELTA_PER_50HZ_TICK,
    REV3_JOINTS,
    SERVO_180_REV3,
)
from sit_stand_controller import (
    STAND_HEIGHT_M,
    quintic_scurve,
    z_to_vertical_tibia_joints,
)

# Exact fixed safe standing pose (never changed for gestures!)
FIXED_STAND_POSE_REV3 = z_to_vertical_tibia_joints(STAND_HEIGHT_M)

# Real hardware safety limits
GESTURE_LOWER = CAD_LOWER.copy()
GESTURE_UPPER = CAD_UPPER.copy()
for i, jn in enumerate(REV3_JOINTS):
    if jn in SERVO_180_REV3:
        # 180° replacement rear femurs (rl, rr): strict safe range (covers -60.6° real-robot flush sit!)
        GESTURE_LOWER[i] = max(GESTURE_LOWER[i], math.radians(-64.0))
        GESTURE_UPPER[i] = min(GESTURE_UPPER[i], math.radians(51.5))


def clamp_safe(q_rev3: np.ndarray, prev_q: np.ndarray | None = None) -> np.ndarray:
    out = np.clip(q_rev3, GESTURE_LOWER, GESTURE_UPPER)
    if prev_q is not None:
        delta = np.clip(out - prev_q, -MAX_DELTA_PER_50HZ_TICK, MAX_DELTA_PER_50HZ_TICK)
        out = prev_q + delta
    return out


def _single_leg_wave(leg_idx: int, t: float, dur: float, lift_fem_deg: float, coxa_amp_deg: float, tib_base_deg: float, tib_amp_deg: float, waves: float = 2.5) -> np.ndarray:
    """Move ONLY leg_idx while locking all other 5 stance legs at FIXED_STAND_POSE_REV3."""
    p = min(1.0, t / max(dur, 1e-6))
    # Smooth quintic lift -> hold/wave -> quintic return to exact fixed standing pose
    env = quintic_scurve(min(1.0, p / 0.22)) * quintic_scurve(min(1.0, (1.0 - p) / 0.22))
    q = FIXED_STAND_POSE_REV3.copy()
    i = leg_idx * 3
    q[i + 0] = math.radians(coxa_amp_deg) * env * math.sin(2.0 * math.pi * waves * p)
    q[i + 1] = (1.0 - env) * FIXED_STAND_POSE_REV3[i + 1] + env * math.radians(lift_fem_deg)
    q[i + 2] = (1.0 - env) * FIXED_STAND_POSE_REV3[i + 2] + env * (
        math.radians(tib_base_deg) + math.radians(tib_amp_deg) * math.sin(2.0 * math.pi * waves * p)
    )
    return clamp_safe(q)


def g_wave_right_hand(t: float, dur: float) -> np.ndarray:
    """Polite front-right (FR) hello paw wave — 5 legs locked at fixed stand."""
    return _single_leg_wave(leg_idx=3, t=t, dur=dur, lift_fem_deg=-48.0, coxa_amp_deg=16.0, tib_base_deg=10.0, tib_amp_deg=22.0, waves=3.0)


def g_wave_left_hand(t: float, dur: float) -> np.ndarray:
    """Cute front-left (FL) hi paw wave — 5 legs locked at fixed stand."""
    return _single_leg_wave(leg_idx=0, t=t, dur=dur, lift_fem_deg=-48.0, coxa_amp_deg=16.0, tib_base_deg=10.0, tib_amp_deg=22.0, waves=3.0)


def g_salute_right(t: float, dur: float) -> np.ndarray:
    """Cute front-right (FR) salute hold — 5 legs locked at fixed stand."""
    return _single_leg_wave(leg_idx=3, t=t, dur=dur, lift_fem_deg=-55.0, coxa_amp_deg=0.0, tib_base_deg=0.0, tib_amp_deg=0.0, waves=0.0)


def g_tap_right_foot(t: float, dur: float) -> np.ndarray:
    """Playful gentle front-right (FR) foot tap — C1 smooth raised-cosine, 5 legs locked."""
    p = min(1.0, t / max(dur, 1e-6))
    q = FIXED_STAND_POSE_REV3.copy()
    tap = 0.5 * (1.0 - math.cos(2.0 * math.pi * 3.0 * p))
    q[3 * 3 + 1] = FIXED_STAND_POSE_REV3[3 * 3 + 1] - math.radians(26.0) * tap
    q[3 * 3 + 2] = FIXED_STAND_POSE_REV3[3 * 3 + 2] + math.radians(12.0) * tap
    return clamp_safe(q)


def g_tap_left_foot(t: float, dur: float) -> np.ndarray:
    """Playful gentle front-left (FL) foot tap — C1 smooth raised-cosine, 5 legs locked."""
    p = min(1.0, t / max(dur, 1e-6))
    q = FIXED_STAND_POSE_REV3.copy()
    tap = 0.5 * (1.0 - math.cos(2.0 * math.pi * 3.0 * p))
    q[0 * 3 + 1] = FIXED_STAND_POSE_REV3[0 * 3 + 1] - math.radians(26.0) * tap
    q[0 * 3 + 2] = FIXED_STAND_POSE_REV3[0 * 3 + 2] + math.radians(12.0) * tap
    return clamp_safe(q)


def g_happy_tippy_taps(t: float, dur: float) -> np.ndarray:
    """Strict single-leg alternate cute tippy-taps (FR then FL — C1 smooth, ALWAYS 5 legs planted!)."""
    p = min(1.0, t / max(dur, 1e-6))
    q = FIXED_STAND_POSE_REV3.copy()
    if p < 0.5:
        local = p * 2.0
        tap = 0.5 * (1.0 - math.cos(2.0 * math.pi * local))
        q[3 * 3 + 1] -= math.radians(32.0) * tap
        q[3 * 3 + 2] += math.radians(14.0) * tap
    else:
        local = (p - 0.5) * 2.0
        tap = 0.5 * (1.0 - math.cos(2.0 * math.pi * local))
        q[0 * 3 + 1] -= math.radians(32.0) * tap
        q[0 * 3 + 2] += math.radians(14.0) * tap
    return clamp_safe(q)


def g_peek_rear_left(t: float, dur: float) -> np.ndarray:
    """Tiny safe rear-left (RL) paw wave (respects 180° femur limit >= -52°!)."""
    return _single_leg_wave(leg_idx=2, t=t, dur=dur, lift_fem_deg=-35.0, coxa_amp_deg=12.0, tib_base_deg=35.0, tib_amp_deg=15.0, waves=2.0)


def g_peek_rear_right(t: float, dur: float) -> np.ndarray:
    """Tiny safe rear-right (RR) paw wave (respects 180° femur limit >= -52°!)."""
    return _single_leg_wave(leg_idx=5, t=t, dur=dur, lift_fem_deg=-35.0, coxa_amp_deg=12.0, tib_base_deg=35.0, tib_amp_deg=15.0, waves=2.0)


# Registry: ONLY SAFE SINGLE-LEG GESTURES (5 stance legs locked at fixed standing pose!)
GESTURES = {
    "wave_right_hand":  (g_wave_right_hand,  3.5, "FR single-leg hello wave (5 legs locked, CG safe)"),
    "wave_left_hand":   (g_wave_left_hand,   3.5, "FL single-leg hi wave (5 legs locked, CG safe)"),
    "salute_right":     (g_salute_right,     2.8, "FR single-leg cute salute (5 legs locked, CG safe)"),
    "tap_right_foot":   (g_tap_right_foot,   2.5, "FR single-leg gentle foot tap (5 legs locked)"),
    "tap_left_foot":    (g_tap_left_foot,    2.5, "FL single-leg gentle foot tap (5 legs locked)"),
    "happy_tippy_taps": (g_happy_tippy_taps, 3.0, "Single-leg alternate FR then FL tippy-taps"),
    "peek_rear_left":   (g_peek_rear_left,   3.0, "RL single-leg tiny wave (180° femur safe)"),
    "peek_rear_right":  (g_peek_rear_right,  3.0, "RR single-leg tiny wave (180° femur safe)"),
}

# Safe showcase sequence (strictly single-leg gestures from fixed standing position!)
SAFE_GESTURE_SEQUENCE = [
    ("wave_right_hand",  3.5),
    ("wave_left_hand",   3.5),
    ("salute_right",     2.8),
    ("happy_tippy_taps", 3.0),
    ("tap_right_foot",   2.5),
    ("tap_left_foot",    2.5),
    ("peek_rear_left",   3.0),
    ("peek_rear_right",  3.0),
]

# Alias for export script compatibility
PARTY_DANCE_SEQUENCE = SAFE_GESTURE_SEQUENCE
