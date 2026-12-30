# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Single Source of Truth for the Spider Robot 18-DOF Hexapod (REV 3.0)
Hardware Specifications, Calibration, Kinematic Limits, and Safety Rules.

All values are taken verbatim from:
  - src/hexapod_spider_description/urdf/hexapod_spider_description.urdf
  - src/hexapod_spider_description/urdf/hexapod_spider_description.xacro
  - src/hexapod_spider_description/config/hexapod_controllers.yaml
  - src/phantomx_gazebo/scripts/spider_gait_engine.py
  - src/phantomx_gazebo/scripts/joint_state_urdf_bridge.py
  - src/phantomx_gazebo/scripts/motor_safety_governor.py
  - src/phantomx_gazebo/scripts/lsc32_hardware_bridge.py
  - src/phantomx_gazebo/scripts/servo_feedback_reader.py
  - README.md (Sections 3, 4, 7)
"""

import math
from pathlib import Path
import numpy as np

# ---------------------------------------------------------------------------
# Portable Relative Paths (works on ANY machine & Ubuntu/ROS version!)
# ---------------------------------------------------------------------------
MUJOCO_DIR = Path(__file__).resolve().parent
REPO_ROOT = MUJOCO_DIR.parent
DESCRIPTION_DIR = REPO_ROOT / "ros1_ws" / "src" / "hexapod_spider_description"
URDF_PATH = str(DESCRIPTION_DIR / "urdf" / "hexapod_spider_description.urdf")
MESHES_DIR = str(DESCRIPTION_DIR / "meshes")
DEFAULT_FIELD_XML = str(MUJOCO_DIR / "assets" / "hexapod_spider_rev3_field.xml")
DEFAULT_CAD_XML = str(MUJOCO_DIR / "assets" / "hexapod_spider_rev3_cad.xml")
DEFAULT_MODEL_PATH = str(MUJOCO_DIR / "pretrained" / "omni_rev3_v2" / "best_model.zip")
DEFAULT_VECNORM_PATH = str(MUJOCO_DIR / "pretrained" / "omni_rev3_v2" / "vecnormalize.pkl")

# ---------------------------------------------------------------------------
# Ordered Legs & Joint Naming (REV 3.0 <-> Legacy <-> LSC-32 Hardware)
# ---------------------------------------------------------------------------
LEGS = ["fl", "ml", "rl", "fr", "mr", "rr"]

REV3_JOINTS = [
    f"{leg}_{part}_joint"
    for leg in LEGS
    for part in ("coxa", "femur", "tibia")
]

# Legacy <-> REV 3.0 mapping & sign table (from joint_state_urdf_bridge.py)
JOINT_MAP = [
    ("j_c1_lf",    "fl_coxa_joint",   1.0),
    ("j_thigh_lf", "fl_femur_joint",  1.0),
    ("j_tibia_lf", "fl_tibia_joint", -1.0),
    ("j_c1_lm",    "ml_coxa_joint",   1.0),
    ("j_thigh_lm", "ml_femur_joint",  1.0),
    ("j_tibia_lm", "ml_tibia_joint", -1.0),
    ("j_c1_lr",    "rl_coxa_joint",   1.0),
    ("j_thigh_lr", "rl_femur_joint",  1.0),
    ("j_tibia_lr", "rl_tibia_joint", -1.0),
    ("j_c1_rf",    "fr_coxa_joint",   1.0),
    ("j_thigh_rf", "fr_femur_joint",  1.0),
    ("j_tibia_rf", "fr_tibia_joint", -1.0),
    ("j_c1_rm",    "mr_coxa_joint",   1.0),
    ("j_thigh_rm", "mr_femur_joint",  1.0),
    ("j_tibia_rm", "mr_tibia_joint", -1.0),
    ("j_c1_rr",    "rr_coxa_joint",   1.0),
    ("j_thigh_rr", "rr_femur_joint",  1.0),
    ("j_tibia_rr", "rr_tibia_joint", -1.0),
]

REV3_TO_LEGACY = {new: (old, sgn) for old, new, sgn in JOINT_MAP}
LEGACY_TO_REV3 = {old: (new, sgn) for old, new, sgn in JOINT_MAP}

# Physical LSC-32 servo IDs (from lsc32_hardware_bridge.py)
LEGACY_TO_SERVO_ID = {
    "j_c1_lf": 8,  "j_thigh_lf": 7,  "j_tibia_lf": 6,
    "j_c1_lm": 5,  "j_thigh_lm": 4,  "j_tibia_lm": 3,
    "j_c1_lr": 2,  "j_thigh_lr": 1,  "j_tibia_lr": 0,
    "j_c1_rf": 22, "j_thigh_rf": 23, "j_tibia_rf": 24,
    "j_c1_rm": 25, "j_thigh_rm": 26, "j_tibia_rm": 27,
    "j_c1_rr": 28, "j_thigh_rr": 29, "j_tibia_rr": 30,
}

# Field replacement 180-degree rear femurs (16x 270° + 2x 180°)
SERVO_180_LEGACY = {"j_thigh_lr", "j_thigh_rr"}
SERVO_180_REV3 = {"rl_femur_joint", "rr_femur_joint"}

# ---------------------------------------------------------------------------
# REV 3.0 Mass & Geometric Constants
# ---------------------------------------------------------------------------
CAD_TOTAL_MASS_KG = 3.221743
CAD_BASE_MASS_KG = 2.064031
FIELD_TOTAL_MASS_KG = 4.50       # 3.30 kg chassis/LiPo + 1.20 kg SICK MultiScan 100
FIELD_EXTRA_PAYLOAD_KG = FIELD_TOTAL_MASS_KG - CAD_TOTAL_MASS_KG  # 1.278257 kg

# REV 3.0 CAD link lengths (meters)
COXA_LENGTH_REV3 = 0.03400
FEMUR_LENGTH_REV3 = 0.08940
TIBIA_LENGTH_REV3 = 0.11658      # to ball center
FOOT_BALL_RADIUS = 0.03250       # OD 65 mm hollow black rubber ball shoe
TIBIA_OUTER_LENGTH = TIBIA_LENGTH_REV3 + FOOT_BALL_RADIUS  # 0.14908 m

# Legacy spider_gait_engine.py link lengths (meters)
L_COXA_LEGACY = 0.054
L_THIGH_LEGACY = 0.066
L_TIBIA_LEGACY = 0.120

# Standing height & key frames (REP-103)
STAND_BASE_HEIGHT_M = 0.188862   # base_footprint -> base_link z
LIDAR_OFFSET_Z_M = 0.188755      # base_link -> lidar_link z
IMU_OFFSET_Z_M = 0.025           # base_link -> imu_link z

# Leg mounting azimuths (REV 3.0 URDF yaw angles, rad)
LEG_MOUNT_YAW_REV3 = {
    "fl":  math.radians(45.0),
    "ml":  math.radians(90.0),
    "rl":  math.radians(135.0),
    "fr":  math.radians(-45.0),
    "mr":  math.radians(-90.0),
    "rr":  math.radians(-135.0),
}

# Legacy spider_gait_engine.py azimuths (for exact Delta-IK compatibility)
LEGACY_LEG_THETA = {
    "rf": math.radians(45),
    "rm": math.radians(0),
    "rr": math.radians(-45),
    "lf": math.radians(135),
    "lm": math.radians(180),
    "lr": math.radians(225),
}

# Pentapod Metachronal Wave Gait (beta = 5/6 stance, 1/6 swing)
WAVE_OFFSETS_REV3 = {
    "fl": 0.0,
    "mr": 1.0 / 6.0,
    "rl": 2.0 / 6.0,
    "fr": 3.0 / 6.0,
    "ml": 4.0 / 6.0,
    "rr": 5.0 / 6.0,
}
SWING_DUTY_CYCLE = 1.0 / 6.0
DEFAULT_CYCLE_TIME_S = 0.8
DEFAULT_SWING_HEIGHT_M = 0.04
DEFAULT_STRIDE_X_M = 0.05
DEFAULT_STRIDE_Y_M = 0.02
DEFAULT_STRIDE_T_M = 0.04
DEFAULT_STAND_Y_M = 0.12
DEFAULT_STAND_Z_M = 0.12

# ---------------------------------------------------------------------------
# Actuator Specs (RDS3115 MG & Gazebo PositionJointInterface)
# ---------------------------------------------------------------------------
SERVO_EFFORT_LIMIT_NM = 1.471    # 15 kg*cm
SERVO_VELOCITY_LIMIT_RAD_S = 6.280
JOINT_DAMPING = 0.05
JOINT_FRICTION = 0.02
GAZEBO_PID = {"p": 20.0, "i": 0.1, "d": 1.0}

# Ball foot shoe rubber contact parameters (from hexapod_spider_description.xacro)
FOOT_MU1 = 1.8
FOOT_MU2 = 1.8
FOOT_KP = 250000.0
FOOT_KD = 15.0

# ---------------------------------------------------------------------------
# Joint Limits (radians)
# ---------------------------------------------------------------------------
# CAD limits (REV 3.0 URDF) + true 270° RDS3115 MG tibia servo stroke (±135°)
CAD_LIMITS_REV3 = {}
for leg in LEGS:
    CAD_LIMITS_REV3[f"{leg}_coxa_joint"]  = (-0.349066, 0.349066)   # +-20 deg (collision-free)
    CAD_LIMITS_REV3[f"{leg}_femur_joint"] = (-1.308997, 1.308997)   # +-75 deg
    CAD_LIMITS_REV3[f"{leg}_tibia_joint"] = (-2.356194, 2.356194)   # +-135 deg (real 270° tibia servo!)

# Real hardware Motor Safety Governor limits mapped to REV 3.0 frame
# Legacy: c1 [-0.6, 0.6], thigh [-0.5, 1.2] (180° lr/rr [-0.5, 0.9]), tibia [-1.3, 0.1]
# REV 3.0 flips tibia sign (-1) -> tibia [-0.1, 1.3]
# Intersected with CAD collision-free limits for guaranteed safe hardware deployment!
SAFE_LIMITS_REV3 = {}
for leg in LEGS:
    coxa_lo, coxa_hi = CAD_LIMITS_REV3[f"{leg}_coxa_joint"]
    SAFE_LIMITS_REV3[f"{leg}_coxa_joint"] = (max(-0.6, coxa_lo), min(0.6, coxa_hi))

    fem_name = f"{leg}_femur_joint"
    fem_hi = 0.9 if fem_name in SERVO_180_REV3 else 1.2
    SAFE_LIMITS_REV3[fem_name] = (-0.5, fem_hi)

    SAFE_LIMITS_REV3[f"{leg}_tibia_joint"] = (-0.1, 1.3)

# Recommended standing pose (REV 3.0 URDF: chassis height 188.9 mm)
STAND_POSE_REV3 = np.array([
    val
    for _ in LEGS
    for val in (0.0, math.radians(25.0), math.radians(65.0))  # 0, +0.4363, +1.1345 rad
], dtype=np.float64)

# Legacy standing pose (spider_gait_engine.py: coxa=0, femur=+0.8, tibia=-0.8 -> REV3 +0.8)
LEGACY_STAND_POSE_REV3 = np.array([
    val
    for _ in LEGS
    for val in (0.0, 0.8, 0.8)
], dtype=np.float64)

# Joint limit arrays ordered identically to REV3_JOINTS
CAD_LOWER = np.array([CAD_LIMITS_REV3[j][0] for j in REV3_JOINTS], dtype=np.float64)
CAD_UPPER = np.array([CAD_LIMITS_REV3[j][1] for j in REV3_JOINTS], dtype=np.float64)
SAFE_LOWER = np.array([SAFE_LIMITS_REV3[j][0] for j in REV3_JOINTS], dtype=np.float64)
SAFE_UPPER = np.array([SAFE_LIMITS_REV3[j][1] for j in REV3_JOINTS], dtype=np.float64)

# Motor Safety Governor rate limit (0.20 rad/tick @ 50 Hz = 10.0 rad/s)
MAX_DELTA_PER_50HZ_TICK = 0.20

# ---------------------------------------------------------------------------
# LSC-32 UART Bridge Constraints (9600 baud, 61B packet -> 10 Hz)
# ---------------------------------------------------------------------------
LSC_BAUD = 9600
LSC_RATE_HZ = 10.0
LSC_PERIOD_S = 0.10
LSC_MIN_PW = 500
LSC_MAX_PW = 2500
LSC_CENTER_PW = 1500

# ---------------------------------------------------------------------------
# ADS1115 + TCA9548A Encoder Feedback Hardware Parameters
# ---------------------------------------------------------------------------
TCA_ADDR = 0x70
ADS_ADDR = 0x48
ADS_GAIN_FSR_V = 4.096
ADS_RESOLUTION = 32768.0
ADS_LSB_V = ADS_GAIN_FSR_V / ADS_RESOLUTION   # 125 uV/count
ENCODER_POLL_HZ = 20.0

# Exact per-joint calibration endpoints from servo_feedback_reader.py
ENCODER_CALIBRATION_LEGACY = {
    old: {"v_min": 0.08, "v_max": 3.01, "theta_min": -2.35619, "theta_max": 2.35619}
    for old, _, _ in JOINT_MAP
}
# Locked bench calibrations
ENCODER_CALIBRATION_LEGACY["j_tibia_lr"] = {"v_min": 0.081, "v_max": 3.006, "theta_min": -2.35619, "theta_max": 2.35619}
ENCODER_CALIBRATION_LEGACY["j_thigh_lr"] = {"v_min": 0.084, "v_max": 2.960, "theta_min": -1.57079, "theta_max": 1.57079}
ENCODER_CALIBRATION_LEGACY["j_c1_lr"]    = {"v_min": 0.083, "v_max": 3.013, "theta_min": -2.35619, "theta_max": 2.35619}
ENCODER_CALIBRATION_LEGACY["j_thigh_rr"]["theta_min"] = -1.57079
ENCODER_CALIBRATION_LEGACY["j_thigh_rr"]["theta_max"] = 1.57079

# ---------------------------------------------------------------------------
# Electro-Thermal Model Constants (README Section 4.4, 4.50 kg field load)
# ---------------------------------------------------------------------------
THERMAL_R_ARMATURE_OHM = 1.58
THERMAL_KT_NM_PER_A = 0.996
THERMAL_R_TH_C_PER_W = 8.85
THERMAL_C_TH_J_PER_C = 14.5
THERMAL_MAX_TEMP_C = 110.0


def rad_to_lsc_pw(angle_rad: float, legacy_joint_name: str, full_270_tibia: bool = False) -> int:
    """
    Exact LSC-32 PWM mapping from lsc32_hardware_bridge.py.
    When full_270_tibia=True, unlocks the real 270° tibia servo stroke (-2.356..+2.356 rad -> 500..2500 us)
    needed for exact perpendicular-tibia sitting on the base spikes!
    """
    if full_270_tibia and "tibia" in legacy_joint_name:
        angle_rad = max(-2.356194, min(2.356194, float(angle_rad)))
    elif legacy_joint_name in SERVO_180_LEGACY:
        angle_rad = max(-1.3, min(1.3, float(angle_rad)))
    else:
        angle_rad = max(-1.3, min(1.3, float(angle_rad)))
    span = 1.57079 if legacy_joint_name in SERVO_180_LEGACY else 2.35619
    pw = LSC_CENTER_PW + int(round((angle_rad / span) * 1000.0))
    return max(LSC_MIN_PW, min(LSC_MAX_PW, pw))


def lsc_pw_to_rad(pw: int, legacy_joint_name: str) -> float:
    """Inverse LSC-32 PWM mapping."""
    span = 1.57079 if legacy_joint_name in SERVO_180_LEGACY else 2.35619
    return ((float(pw) - LSC_CENTER_PW) / 1000.0) * span


def quantize_lsc32_rev3(angles_rev3: np.ndarray) -> np.ndarray:
    """Simulate exact 1 us integer PWM quantization of the Hiwonder LSC-32."""
    out = np.empty_like(angles_rev3, dtype=np.float64)
    for i, name in enumerate(REV3_JOINTS):
        old_name, sgn = REV3_TO_LEGACY[name]
        pw = rad_to_lsc_pw(angles_rev3[i] * sgn, old_name)
        out[i] = lsc_pw_to_rad(pw, old_name) * sgn
    return out


def rev3_to_legacy_array(angles_rev3: np.ndarray) -> dict:
    """Convert ordered 18-element REV 3.0 array into legacy JointState dict."""
    return {
        REV3_TO_LEGACY[name][0]: float(angles_rev3[i] * REV3_TO_LEGACY[name][1])
        for i, name in enumerate(REV3_JOINTS)
    }


def legacy_dict_to_rev3(legacy_dict: dict) -> np.ndarray:
    """Convert legacy JointState dict into ordered 18-element REV 3.0 array."""
    out = np.zeros(len(REV3_JOINTS), dtype=np.float64)
    for i, name in enumerate(REV3_JOINTS):
        old_name, sgn = REV3_TO_LEGACY[name]
        out[i] = float(legacy_dict.get(old_name, 0.0)) * sgn
    return out
