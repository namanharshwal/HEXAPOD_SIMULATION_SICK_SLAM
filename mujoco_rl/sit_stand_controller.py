# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Exact Z-Axis Sit / Stand Controller with Perpendicular Tibia Foot Geometry (REV 3.0).

Geometry verified directly from SolidWorks base_bottom.STL & MuJoCo:
  - Base spikes bottom (z_min of base_bottom.STL): -0.0819 m below base_link
  - Seated chassis height (base spikes flush on Z=0): 0.0819 m
  - Recommended standing pose: coxa=0°, femur=+25°, tibia=+65° -> z=0.1869 m, tibia_from_vert=0.00°
  - Perpendicular tibia constraint: femur + tibia = 90° (tibia stays EXACTLY vertical!)
    Valid from z=0.2123 m (fem=+45°, tib=+45°) down to z=0.1569 m (fem=+5°, tib=+85° CAD limit).
  - Below z=0.1569 m down to base spikes z=0.0819 m:
    tibia is held squarely at its mechanical stop (+85.0°) while femur raises smoothly to -30.5°
    so all 6 hollow rubber ball shoes rest gently on Z=0 flush with the base spikes!
  - Uses quintic minimum-jerk S-curve s5(p) = 6p^5 - 15p^4 + 10p^3 for zero velocity
    and zero acceleration at start & stop (zero shock on RDS3115 MG gears).
"""

import math
import numpy as np

from hardware_params import (
    CAD_LOWER,
    CAD_UPPER,
    FEMUR_LENGTH_REV3,
    LEGS,
    TIBIA_OUTER_LENGTH,
)

# Exact heights (meters) with real 270° RDS3115 MG tibia servos (±135°)
BASE_SPIKE_HEIGHT_M = 0.0819     # base_bottom.STL z_min = -0.0819 m
STAND_HEIGHT_M = 0.1869          # coxa=0°, femur=+25°, tibia=+65° (tibia vertical 0.00°)
TIBIA_MAX_CAD_RAD = math.radians(135.0)  # REAL 270° tibia servo limit (+135.0°!)
TIBIA_VERT_LIMIT_HEIGHT_M = FEMUR_LENGTH_REV3 * math.sin(math.radians(-45.0)) + TIBIA_OUTER_LENGTH  # 0.0859 m

# Exact seated joint pose calibrated to REAL hardware (closes 15.0 mm / 1.5 cm gap under base spikes!):
#   - femur = -60.6° (-1.0577 rad): raises all 6 feet by exact 15.0 mm relative to -48.7° CAD nominal
#   - tibia = +135.0° (+2.3562 rad = 500 us): MAX curl of real 270° tibia servo (closest to vertical!)
#   - On real robot: 1051 us (270° front/mid femur), 827 us (180° rl/rr femur), 500 us (270° tibia)
SIT_FEMUR_RAD = math.radians(-60.6)
SIT_TIBIA_RAD = math.radians(135.0)
SIT_POSE_REV3 = np.array([v for _ in LEGS for v in (0.0, SIT_FEMUR_RAD, SIT_TIBIA_RAD)], dtype=np.float64)
STAND_VERTICAL_POSE_REV3 = np.array(
    [v for _ in LEGS for v in (0.0, math.radians(25.0), math.radians(65.0))], dtype=np.float64
)


def quintic_scurve(p: float) -> float:
    """Minimum-jerk quintic S-curve: s(0)=0, s(1)=1, s'(0)=s'(1)=0, s''(0)=s''(1)=0."""
    p = max(0.0, min(1.0, float(p)))
    return p * p * p * (10.0 + p * (-15.0 + 6.0 * p))


def z_to_vertical_tibia_joints(target_z_m: float, coxa_rad: float = 0.0) -> np.ndarray:
    """
    Solve exact Z-axis height -> REV 3.0 joint angles keeping the tibia foot
    as perpendicular to the ground as physically possible within CAD limits.

    For z >= 0.1569 m: femur + tibia == 90.0° (EXACT 0.00° perpendicular tibia!).
    For 0.0819 m <= z < 0.1569 m: tibia held at +85.0° CAD limit, femur solves exact foot Z=0.
    """
    z = max(BASE_SPIKE_HEIGHT_M, min(0.218, float(target_z_m)))
    tibia_vert_z = TIBIA_OUTER_LENGTH  # height of tibia foot contact below knee when vertical

    # First check exact vertical tibia solution (femur + tibia = 90°)
    sin_fem_vert = max(-1.0, min(1.0, (z - tibia_vert_z) / FEMUR_LENGTH_REV3))
    fem_vert = math.asin(sin_fem_vert)
    tib_vert = (math.pi * 0.5) - fem_vert

    if tib_vert <= TIBIA_MAX_CAD_RAD + 1e-6:
        femur = fem_vert
        tibia = tib_vert
    else:
        # Below z=0.1569 m: hold tibia squarely at +85° CAD limit and solve exact femur
        # so foot_bottom_rel_base = -(L_fem * sin(fem) + L_tib_outer * sin(fem + tib)) = -z
        tibia = TIBIA_MAX_CAD_RAD
        # Solve A * sin(fem) + B * cos(fem) = z
        a = FEMUR_LENGTH_REV3 + TIBIA_OUTER_LENGTH * math.cos(tibia)
        b = TIBIA_OUTER_LENGTH * math.sin(tibia)
        r = math.hypot(a, b)
        phi = math.atan2(b, a)
        sin_arg = max(-1.0, min(1.0, z / r))
        femur = math.asin(sin_arg) - phi

    pose = np.array([v for _ in LEGS for v in (coxa_rad, femur, tibia)], dtype=np.float64)
    return np.clip(pose, CAD_LOWER, CAD_UPPER)


def blend_to_z_joints(current_pose: np.ndarray, target_z_m: float, alpha: float) -> np.ndarray:
    """Smoothly blend any arbitrary leg pose toward a clean Z-axis vertical-tibia pose."""
    goal = z_to_vertical_tibia_joints(target_z_m)
    return (1.0 - alpha) * current_pose + alpha * goal
