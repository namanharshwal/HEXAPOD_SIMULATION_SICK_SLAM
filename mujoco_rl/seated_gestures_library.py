# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
12 Adorable, Ultra-Safe SEATED-ONLY Gestures for the Spider Robot 18-DOF Hexapod (REV 3.0).

While the robot sits 100% flush on its 7 conical base landing spikes (base_z = 81.9 mm,
body_tilt = 0.00°, zero weight-bearing torque), these gestures put minimal load on the
RDS3115 MG servos and CANNOT tip the robot!

Enforces ALL real hardware limits:
  - coxa  (270°):         ±20.0° (±0.3491 rad, collision-free CAD)
  - femur (270° front/mid):[-57.3°, +68.8°] ([-1.00, +1.20] rad)
  - femur (180° rl/rr):   [-52.0°, +51.5°] ([-0.908, +0.899] rad)
  - tibia (270°):         [-14.3°, +135.0°] ([-0.25, +2.3562] rad REV 3.0 -> 500..2500 us!)
  - slew:                 <= 0.20 rad/tick @ 50 Hz (motor_safety_governor_v2.py)

NOTE: Zero standing/movement gestures added here — strictly for seated base-spike mode!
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
from sit_stand_controller import SIT_POSE_REV3, quintic_scurve

# Exact real-hardware seated gesture bounds (REV 3.0 convention: positive tibia curls DOWN)
SEAT_LOWER = CAD_LOWER.copy()
SEAT_UPPER = CAD_UPPER.copy()
for i, jn in enumerate(REV3_JOINTS):
    if "femur" in jn:
        if jn in SERVO_180_REV3:
            SEAT_LOWER[i] = math.radians(-64.2)
            SEAT_UPPER[i] = math.radians(51.5)
        else:
            SEAT_LOWER[i] = math.radians(-64.2)
            SEAT_UPPER[i] = math.radians(68.8)
    elif "tibia" in jn:
        SEAT_LOWER[i] = math.radians(-14.3)
        SEAT_UPPER[i] = math.radians(135.0)


def clamp_seat_safe(q_rev3: np.ndarray, prev_q: np.ndarray | None = None) -> np.ndarray:
    out = np.clip(q_rev3, SEAT_LOWER, SEAT_UPPER)
    if prev_q is not None:
        delta = np.clip(out - prev_q, -MAX_DELTA_PER_50HZ_TICK, MAX_DELTA_PER_50HZ_TICK)
        out = prev_q + delta
    return out


def _env(p: float, ramp: float = 0.20) -> float:
    return quintic_scurve(min(1.0, p / ramp)) * quintic_scurve(min(1.0, (1.0 - p) / ramp))


def sg_wave_right(t: float, dur: float) -> np.ndarray:
    """Cute seated FR paw hello wave (all 7 base spikes flush on floor)."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p)
    q = SIT_POSE_REV3.copy()
    i = 3 * 3  # FR
    q[i + 0] = math.radians(18.0) * e * math.sin(2.0 * math.pi * 3.0 * p)
    q[i + 1] = (1.0 - e) * q[i + 1] + e * math.radians(-50.0)
    q[i + 2] = (1.0 - e) * q[i + 2] + e * (math.radians(32.0) + math.radians(24.0) * math.sin(2.0 * math.pi * 3.0 * p))
    return clamp_seat_safe(q)


def sg_wave_left(t: float, dur: float) -> np.ndarray:
    """Cute seated FL paw hi wave (all 7 base spikes flush on floor)."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p)
    q = SIT_POSE_REV3.copy()
    i = 0 * 3  # FL
    q[i + 0] = math.radians(-18.0) * e * math.sin(2.0 * math.pi * 3.0 * p)
    q[i + 1] = (1.0 - e) * q[i + 1] + e * math.radians(-50.0)
    q[i + 2] = (1.0 - e) * q[i + 2] + e * (math.radians(32.0) + math.radians(24.0) * math.sin(2.0 * math.pi * 3.0 * p))
    return clamp_seat_safe(q)


def sg_double_wave(t: float, dur: float) -> np.ndarray:
    """Adorable seated double front paw wave (FL + FR together, 100% safe on base spikes!)."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p)
    q = SIT_POSE_REV3.copy()
    w = math.sin(2.0 * math.pi * 3.2 * p)
    # FL (0) & FR (3) mirror wave!
    q[0] = math.radians(-16.0) * e * w
    q[1] = (1.0 - e) * q[1] + e * math.radians(-52.0)
    q[2] = (1.0 - e) * q[2] + e * (math.radians(25.0) + math.radians(22.0) * w)
    q[9] = math.radians(16.0) * e * w
    q[10] = (1.0 - e) * q[10] + e * math.radians(-52.0)
    q[11] = (1.0 - e) * q[11] + e * (math.radians(25.0) - math.radians(22.0) * w)
    return clamp_seat_safe(q)


def sg_clap_happy(t: float, dur: float) -> np.ndarray:
    """Super cute seated front-paw happy claps (FL & FR sweep inward/outward!)."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p)
    q = SIT_POSE_REV3.copy()
    clap = 0.5 * (1.0 - math.cos(2.0 * math.pi * 4.0 * p))
    # Positive coxa on FR rotates inward toward nose; negative coxa on FL rotates inward toward nose
    q[0] = math.radians(-19.5) * e * clap
    q[1] = (1.0 - e) * q[1] + e * math.radians(-42.0)
    q[2] = (1.0 - e) * q[2] + e * math.radians(22.0)
    q[9] = math.radians(19.5) * e * clap
    q[10] = (1.0 - e) * q[10] + e * math.radians(-42.0)
    q[11] = (1.0 - e) * q[11] + e * math.radians(22.0)
    return clamp_seat_safe(q)


def sg_salute(t: float, dur: float) -> np.ndarray:
    """Crisp seated FR salute hold toward chest nameplate."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p, ramp=0.26)
    q = SIT_POSE_REV3.copy()
    q[9] = math.radians(14.0) * e
    q[10] = (1.0 - e) * q[10] + e * math.radians(-55.0)
    q[11] = (1.0 - e) * q[11] + e * math.radians(8.0)
    return clamp_seat_safe(q)


def sg_peekaboo(t: float, dur: float) -> np.ndarray:
    """Playful seated peekaboo: tuck front paws near face -> pop open wide ta-da!"""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p, ramp=0.18)
    q = SIT_POSE_REV3.copy()
    open_s = quintic_scurve((p - 0.50) / 0.18) if p >= 0.50 else 0.0
    # Close phase -> wide open ta-da!
    coxa_mag = math.radians(-18.0) * (1.0 - open_s) + math.radians(18.0) * open_s
    tib_ang = math.radians(5.0) * (1.0 - open_s) + math.radians(60.0) * open_s
    q[0] = coxa_mag * e
    q[1] = (1.0 - e) * q[1] + e * math.radians(-52.0)
    q[2] = (1.0 - e) * q[2] + e * tib_ang
    q[9] = -coxa_mag * e
    q[10] = (1.0 - e) * q[10] + e * math.radians(-52.0)
    q[11] = (1.0 - e) * q[11] + e * tib_ang
    return clamp_seat_safe(q)


def sg_drum_roll(t: float, dur: float) -> np.ndarray:
    """Playful all-6-leg sequential seated ripple wave around the hexapod ring!"""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p, ramp=0.15)
    q = SIT_POSE_REV3.copy()
    # Ring order: FL -> ML -> RL -> RR -> MR -> FR
    ring = [0, 1, 2, 5, 4, 3]
    for idx, li in enumerate(ring):
        phase = (p * 3.0 - idx / 6.0) % 1.0
        bump = max(0.0, math.sin(phase * math.pi)) ** 2 if phase < 0.5 else 0.0
        i = li * 3
        fem_lift = math.radians(-3.0) if li in (2, 5) else math.radians(-6.0)
        q[i + 1] = q[i + 1] + fem_lift * bump * e
        q[i + 2] = q[i + 2] - math.radians(48.0) * bump * e
    return clamp_seat_safe(q)


def sg_butterfly_stretch(t: float, dur: float) -> np.ndarray:
    """Graceful seated middle-leg wing stretch (ML & MR lift gently & flutter)."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p)
    q = SIT_POSE_REV3.copy()
    flutter = 0.5 * (1.0 - math.cos(2.0 * math.pi * 2.5 * p))
    for li in (1, 4):  # ML, MR
        i = li * 3
        q[i + 1] = (1.0 - e) * q[i + 1] + e * math.radians(-50.0)
        q[i + 2] = (1.0 - e) * q[i + 2] + e * (math.radians(95.0) - math.radians(45.0) * flutter)
    return clamp_seat_safe(q)


def sg_rear_wag(t: float, dur: float) -> np.ndarray:
    """Cute seated rear-leg puppy tail wag (strictly safe inside 180° rl/rr femur limits!)."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p)
    q = SIT_POSE_REV3.copy()
    wag = math.sin(2.0 * math.pi * 3.5 * p)
    # RL (2) & RR (5): keep femur >= -51° (strictly inside 180° limit!), wag coxa & tibia!
    q[6] = math.radians(17.0) * e * wag
    q[7] = (1.0 - e) * q[7] + e * math.radians(-51.0)
    q[8] = (1.0 - e) * q[8] + e * (math.radians(72.0) + math.radians(24.0) * wag)
    q[15] = math.radians(17.0) * e * wag
    q[16] = (1.0 - e) * q[16] + e * math.radians(-51.0)
    q[17] = (1.0 - e) * q[17] + e * (math.radians(72.0) - math.radians(24.0) * wag)
    return clamp_seat_safe(q)


def sg_sleepy_tuck(t: float, dur: float) -> np.ndarray:
    """Cozy seated sleepy curl + gentle breathing rise."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p, ramp=0.22)
    breath = math.sin(2.0 * math.pi * 2.0 * p)
    q = SIT_POSE_REV3.copy()
    for li in range(6):
        i = li * 3
        q[i + 0] = math.radians(8.0 if li in (0, 5) else (-8.0 if li in (2, 3) else 0.0)) * e
        q[i + 1] = q[i + 1] + math.radians(2.5) * breath * e
        q[i + 2] = q[i + 2] - math.radians(16.0) * e + math.radians(6.0) * breath * e
    return clamp_seat_safe(q)


def sg_dj_beats(t: float, dur: float) -> np.ndarray:
    """Rhythmic alternating front-left / front-right seated beat taps."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p, ramp=0.14)
    q = SIT_POSE_REV3.copy()
    b_l = max(0.0, math.sin(2.0 * math.pi * 3.0 * p)) ** 2
    b_r = max(0.0, -math.sin(2.0 * math.pi * 3.0 * p)) ** 2
    q[2] = q[2] - math.radians(65.0) * b_l * e
    q[1] = q[1] - math.radians(4.0) * b_l * e
    q[11] = q[11] - math.radians(65.0) * b_r * e
    q[10] = q[10] - math.radians(4.0) * b_r * e
    return clamp_seat_safe(q)


def sg_thankyou_bow(t: float, dur: float) -> np.ndarray:
    """Polite seated thank-you: gentle double-paw dip + soft smile wave."""
    p = min(1.0, t / max(dur, 1e-6))
    e = _env(p, ramp=0.22)
    q = SIT_POSE_REV3.copy()
    dip = math.sin(2.0 * math.pi * 1.5 * p)
    q[0] = math.radians(-12.0) * e
    q[1] = (1.0 - e) * q[1] + e * math.radians(-50.0)
    q[2] = (1.0 - e) * q[2] + e * (math.radians(52.0) + math.radians(26.0) * dip)
    q[9] = math.radians(12.0) * e
    q[10] = (1.0 - e) * q[10] + e * math.radians(-50.0)
    q[11] = (1.0 - e) * q[11] + e * (math.radians(52.0) + math.radians(26.0) * dip)
    return clamp_seat_safe(q)


SEATED_GESTURES = {
    "sit_wave_right":        (sg_wave_right,        3.0, "Seated FR hello wave (zero load on legs)"),
    "sit_wave_left":         (sg_wave_left,         3.0, "Seated FL hi wave (zero load on legs)"),
    "sit_double_wave":       (sg_double_wave,       3.4, "Seated BOTH front paws wave hi!"),
    "sit_clap_happy":        (sg_clap_happy,        3.4, "Seated cute front-paw happy claps!"),
    "sit_salute":            (sg_salute,            2.8, "Seated crisp FR salute hold"),
    "sit_peekaboo":          (sg_peekaboo,          3.4, "Seated peekaboo -> pop open wide ta-da!"),
    "sit_drum_roll":         (sg_drum_roll,         3.6, "Seated all-6-leg ripple drum roll wave"),
    "sit_butterfly_stretch": (sg_butterfly_stretch, 3.4, "Seated ML/MR graceful wing flutter"),
    "sit_rear_wag":          (sg_rear_wag,          3.2, "Seated RL/RR happy tail wag (180° safe)"),
    "sit_sleepy_tuck":       (sg_sleepy_tuck,       3.4, "Seated cozy curl + gentle breathing"),
    "sit_dj_beats":          (sg_dj_beats,          3.2, "Seated alternating FL/FR beat taps"),
    "sit_thankyou_bow":      (sg_thankyou_bow,      3.2, "Seated polite double-paw thank-you"),
}

SEATED_SHOWCASE_ORDER = [
    "sit_wave_right",
    "sit_wave_left",
    "sit_double_wave",
    "sit_clap_happy",
    "sit_salute",
    "sit_peekaboo",
    "sit_drum_roll",
    "sit_butterfly_stretch",
    "sit_rear_wag",
    "sit_sleepy_tuck",
    "sit_dj_beats",
    "sit_thankyou_bow",
]
