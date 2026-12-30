# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Gymnasium MuJoCo Environment for the Spider Robot 18-DOF Hexapod (REV 3.0).

Matches the real robot's:
  - SolidWorks REV 3.0 URDF kinematics, masses, inertias, and contact spheres
  - Exact Pentapod Metachronal Wave Delta-IK baseline (spider_gait_engine.py)
  - Exact ADS1115 + TCA9548A 16-bit 20 Hz encoder feedback (servo_feedback_reader.py)
  - Exact Motor Safety Governor clamps (incl. 180° rl/rr rear femurs & 0.20 rad/tick slew)
  - Optional 10 Hz Hiwonder LSC-32 UART rate-limit + 1 us PWM quantization
  - Electro-thermal Joule heat penalty (README §4.4, K_t = 0.996, R_a = 1.58 ohm)

Supports ALL hexapod movement modes:
  omni, forward, backward, strafe_left, strafe_right,
  turn_ccw, turn_cw, diagonal, curved, stand
"""

from __future__ import annotations

import math
import os
import gymnasium as gym
from gymnasium import spaces
import mujoco
import numpy as np

from encoder_sim import ADS1115EncoderSim
from hardware_params import (
    CAD_LOWER,
    CAD_UPPER,
    DEFAULT_CYCLE_TIME_S,
    DEFAULT_STAND_Y_M,
    DEFAULT_STAND_Z_M,
    DEFAULT_STRIDE_T_M,
    DEFAULT_STRIDE_X_M,
    DEFAULT_STRIDE_Y_M,
    DEFAULT_SWING_HEIGHT_M,
    LEGS,
    LEGACY_LEG_THETA,
    LSC_PERIOD_S,
    L_COXA_LEGACY,
    L_THIGH_LEGACY,
    L_TIBIA_LEGACY,
    MAX_DELTA_PER_50HZ_TICK,
    REV3_JOINTS,
    REV3_TO_LEGACY,
    SAFE_LOWER,
    SAFE_UPPER,
    STAND_BASE_HEIGHT_M,
    STAND_POSE_REV3,
    SWING_DUTY_CYCLE,
    THERMAL_KT_NM_PER_A,
    THERMAL_R_ARMATURE_OHM,
    WAVE_OFFSETS_REV3,
    quantize_lsc32_rev3,
)

# Command scaling matching spider_odometry.py physical stride velocities
MAX_CMD_VX_M_S = 0.125
MAX_CMD_VY_M_S = 0.050
MAX_CMD_WZ_RAD_S = 0.400

MOVEMENT_MODES = (
    "omni",
    "forward",
    "backward",
    "strafe_left",
    "strafe_right",
    "turn_ccw",
    "turn_cw",
    "diagonal",
    "curved",
    "stand",
)


def _solve_legacy_ik(x_in: float, y_in: float, z_in: float):
    """Exact Law-of-Cosines IK from spider_gait_engine.py."""
    d_in = math.sqrt(x_in * x_in + y_in * y_in) - L_COXA_LEGACY
    l_in = math.sqrt(d_in * d_in + z_in * z_in)
    max_l = L_THIGH_LEGACY + L_TIBIA_LEGACY - 0.001
    l_in = min(l_in, max_l)

    alpha_in = math.atan2(z_in, d_in)
    val2 = (L_THIGH_LEGACY**2 + l_in**2 - L_TIBIA_LEGACY**2) / (2.0 * L_THIGH_LEGACY * l_in)
    beta_in = math.acos(max(-1.0, min(1.0, val2)))
    thigh_in = alpha_in - beta_in

    val = (L_THIGH_LEGACY**2 + L_TIBIA_LEGACY**2 - l_in**2) / (2.0 * L_THIGH_LEGACY * L_TIBIA_LEGACY)
    gamma_in = math.acos(max(-1.0, min(1.0, val)))
    tibia_in = -(math.pi - gamma_in)

    c1_in = math.atan2(x_in, y_in)
    return c1_in, thigh_in, tibia_in


_BASE_C1, _BASE_THIGH, _BASE_TIBIA = _solve_legacy_ik(0.0, DEFAULT_STAND_Y_M, DEFAULT_STAND_Z_M)

REV3_TO_LEGACY_LEG = {
    "fl": "lf", "ml": "lm", "rl": "lr",
    "fr": "rf", "mr": "rm", "rr": "rr",
}


def compute_wave_delta_ik_rev3(vx_norm: float, vy_norm: float, vt_norm: float, cycle: float, smooth_gait: bool = False) -> np.ndarray:
    """
    Compute the exact Pentapod Metachronal Wave Delta-IK target joint angles in REV 3.0 frame.
    Centered around the verified REV 3.0 standing pose (coxa=0°, femur=+25°, tibia=+65°, h=188.9mm).
    When smooth_gait=True, uses C1 raised-cosine foot lift 0.5*(1-cos(2*pi*p)) so takeoff and
    touchdown have ZERO vertical velocity spike / femur slam!
    """
    out = np.empty(18, dtype=np.float64)
    for li, leg in enumerate(LEGS):
        leg_legacy = REV3_TO_LEGACY_LEG[leg]
        offset = WAVE_OFFSETS_REV3[leg]
        local_cycle = (cycle - offset) % 1.0

        if local_cycle < SWING_DUTY_CYCLE:
            is_swing = True
            phase = local_cycle / SWING_DUTY_CYCLE
        else:
            is_swing = False
            phase = (local_cycle - SWING_DUTY_CYCLE) / (1.0 - SWING_DUTY_CYCLE)

        if is_swing:
            sweep = -math.cos(phase * math.pi)
            if smooth_gait:
                lift = 0.5 * (1.0 - math.cos(2.0 * math.pi * phase)) * DEFAULT_SWING_HEIGHT_M
            else:
                lift = math.sin(phase * math.pi) * DEFAULT_SWING_HEIGHT_M
        else:
            sweep = math.cos(phase * math.pi)
            lift = 0.0

        # Active scaling only when commanded to move
        active = abs(vx_norm) > 0.01 or abs(vy_norm) > 0.01 or abs(vt_norm) > 0.01
        if not active:
            lift = 0.0
            sweep = 0.0

        dx = sweep * (-vy_norm) * DEFAULT_STRIDE_Y_M
        dy = sweep * vx_norm * DEFAULT_STRIDE_X_M

        theta = LEGACY_LEG_THETA[leg_legacy]
        local_y_off = dx * math.cos(theta) + dy * math.sin(theta)
        local_x_off = dx * (-math.sin(theta)) + dy * math.cos(theta)
        local_x_off += sweep * vt_norm * DEFAULT_STRIDE_T_M

        x = local_x_off
        y = DEFAULT_STAND_Y_M + local_y_off
        z = DEFAULT_STAND_Z_M - lift
        if not is_swing and active:
            z -= abs(vt_norm) * abs(sweep) * 0.015

        c1_ik, th_ik, ti_ik = _solve_legacy_ik(x, y, z)
        dc1 = c1_ik - _BASE_C1
        dth = th_ik - _BASE_THIGH
        dti = ti_ik - _BASE_TIBIA

        # Apply legacy deltas then map to REV 3.0 sign convention (tibia flipped -1)
        idx = li * 3
        out[idx + 0] = STAND_POSE_REV3[idx + 0] + dc1
        out[idx + 1] = STAND_POSE_REV3[idx + 1] + dth
        out[idx + 2] = STAND_POSE_REV3[idx + 2] - dti
    return out


def _quat_rotate_inverse(q_wxyz: np.ndarray, v: np.ndarray) -> np.ndarray:
    w, x, y, z = q_wxyz
    qvec = np.array([x, y, z], dtype=np.float64)
    uv = np.cross(qvec, v)
    uuv = np.cross(qvec, uv)
    return v + 2.0 * (w * -uv + uuv)


class HexapodSpiderEnv(gym.Env):
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 50}

    def __init__(
        self,
        xml_path: str = os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "hexapod_spider_rev3_field.xml"),
        action_mode: str = "residual_ik",
        movement_mode: str = "omni",
        control_hz: int = 50,
        episode_seconds: float = 12.0,
        use_governor_limits: bool = True,
        use_encoder_feedback: bool = True,
        use_lsc32_rate_limit: bool = True,
        domain_rand: bool = True,
        residual_scale_rad: float = 0.25,
        direct_scale_rad: float = 0.45,
        joint_smooth_alpha: float = 1.0,
        max_delta_override: float | None = None,
        max_accel_override: float | None = None,
        smooth_gait: bool = False,
        cycle_time_s: float | None = None,
        interp_substeps: bool = False,
        render_mode: str | None = None,
        seed: int | None = None,
    ):
        super().__init__()
        if not os.path.exists(xml_path):
            raise FileNotFoundError(
                f"MJCF model not found at {xml_path}. Run build_mjcf.py first."
            )
        if action_mode not in ("residual_ik", "direct"):
            raise ValueError(f"Unknown action_mode: {action_mode}")
        if movement_mode not in MOVEMENT_MODES:
            raise ValueError(f"Unknown movement_mode: {movement_mode}")

        self.xml_path = xml_path
        self.action_mode = action_mode
        self.movement_mode = movement_mode
        self.control_hz = control_hz
        self.control_dt = 1.0 / control_hz
        self.max_steps = int(episode_seconds * control_hz)
        self.use_governor_limits = use_governor_limits
        self.use_lsc32_rate_limit = use_lsc32_rate_limit
        self.domain_rand = domain_rand
        self.residual_scale = residual_scale_rad
        self.direct_scale = direct_scale_rad
        self.joint_smooth_alpha = float(joint_smooth_alpha)
        self.max_delta_override = max_delta_override
        self.max_accel_override = max_accel_override
        self.smooth_gait = bool(smooth_gait)
        self.cycle_time_s = float(cycle_time_s) if cycle_time_s is not None else DEFAULT_CYCLE_TIME_S
        self.interp_substeps = bool(interp_substeps)
        self.render_mode = render_mode

        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.frame_skip = max(1, int(round(self.control_dt / self.model.opt.timestep)))

        # Store nominal physical values for domain randomization
        self._nominal_floor_friction = self.model.geom_friction[
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        ].copy()
        self._payload_body_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, "field_payload_mass"
        )
        self._nominal_payload_mass = (
            float(self.model.body_mass[self._payload_body_id])
            if self._payload_body_id >= 0
            else 0.0
        )
        self._nominal_act_gain = self.model.actuator_gainprm[:, 0].copy()
        self._nominal_act_bias = self.model.actuator_biasprm[:, 1].copy()

        # Sensor IDs
        self._s_gyro = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
        self._s_quat = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_quat")
        self._s_vel = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, "base_linvel")
        self._s_touch = [
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, f"touch_{leg}")
            for leg in LEGS
        ]
        self._floor_geom_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, "floor")
        self._foot_geom_ids = [
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, f"{leg}_foot_col")
            for leg in LEGS
        ]
        self._stand_key_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_KEY, "stand")

        # Limits
        self.joint_lower = SAFE_LOWER.copy() if use_governor_limits else CAD_LOWER.copy()
        self.joint_upper = SAFE_UPPER.copy() if use_governor_limits else CAD_UPPER.copy()

        # Encoder feedback simulator (ADS1115 + TCA9548A 16-bit @ 20 Hz)
        self.encoder_sim = ADS1115EncoderSim(enabled=use_encoder_feedback)

        # Spaces
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(18,), dtype=np.float32)
        # Obs: grav(3) + gyro(3) + linvel(3) + cmd(3) + enc_pos(18) + enc_vel(18) + prev_act(18) + touch(6) + phase(2) = 74
        self.obs_dim = 74
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(self.obs_dim,), dtype=np.float32
        )

        # Runtime state
        self.rng = np.random.default_rng(seed)
        self.step_count = 0
        self.gait_cycle = 0.0
        self.cmd_norm = np.zeros(3, dtype=np.float64)   # [vx_norm, vy_norm, vt_norm]
        self.prev_action = np.zeros(18, dtype=np.float64)
        self.prev_cmd_angles = STAND_POSE_REV3.copy()
        self.prev_cmd_delta = np.zeros(18, dtype=np.float64)
        self.held_lsc_angles = STAND_POSE_REV3.copy()
        self.last_lsc_time = -1e9
        self.prev_enc_angles = STAND_POSE_REV3.copy()
        self.curr_enc_angles = STAND_POSE_REV3.copy()
        self.curr_enc_vel = np.zeros(18, dtype=np.float64)
        self._renderer = None
        self._viewer = None

    def _sample_command(self) -> np.ndarray:
        m = self.movement_mode
        if m == "forward":
            return np.array([self.rng.uniform(0.45, 1.0), 0.0, 0.0])
        if m == "backward":
            return np.array([self.rng.uniform(-1.0, -0.45), 0.0, 0.0])
        if m == "strafe_left":
            return np.array([0.0, self.rng.uniform(0.45, 1.0), 0.0])
        if m == "strafe_right":
            return np.array([0.0, self.rng.uniform(-1.0, -0.45), 0.0])
        if m == "turn_ccw":
            return np.array([0.0, 0.0, self.rng.uniform(0.45, 1.0)])
        if m == "turn_cw":
            return np.array([0.0, 0.0, self.rng.uniform(-1.0, -0.45)])
        if m == "diagonal":
            sx = self.rng.choice([-1.0, 1.0])
            sy = self.rng.choice([-1.0, 1.0])
            return np.array([sx * self.rng.uniform(0.4, 0.9), sy * self.rng.uniform(0.4, 0.9), 0.0])
        if m == "curved":
            return np.array([
                self.rng.uniform(0.35, 0.9) * self.rng.choice([-1.0, 1.0]),
                0.0,
                self.rng.uniform(0.35, 0.9) * self.rng.choice([-1.0, 1.0]),
            ])
        if m == "stand":
            return np.zeros(3)

        # 'omni' curriculum: balanced mix of ALL movement behaviors!
        choice = self.rng.choice([
            "forward", "backward", "strafe_left", "strafe_right",
            "turn_ccw", "turn_cw", "diagonal", "curved", "stand",
        ], p=[0.20, 0.14, 0.12, 0.12, 0.12, 0.12, 0.07, 0.06, 0.05])
        prev = self.movement_mode
        self.movement_mode = str(choice)
        cmd = self._sample_command()
        self.movement_mode = prev
        return cmd

    def _apply_domain_randomization(self):
        if not self.domain_rand:
            return
        # Rubber ball shoe floor friction variation
        mu_scale = self.rng.uniform(0.75, 1.25)
        self.model.geom_friction[self._floor_geom_id, 0] = self._nominal_floor_friction[0] * mu_scale

        # Payload variation between CAD mass (~3.22 kg) and heavy field load (~4.75 kg)
        if self._payload_body_id >= 0:
            self.model.body_mass[self._payload_body_id] = max(
                0.05, self._nominal_payload_mass + self.rng.uniform(-0.85, 0.25)
            )

        # Servo stiffness variation (battery voltage sag 11.1-12.6V)
        kp_scale = self.rng.uniform(0.85, 1.15)
        self.model.actuator_gainprm[:, 0] = self._nominal_act_gain * kp_scale
        self.model.actuator_biasprm[:, 1] = self._nominal_act_bias * kp_scale

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = np.random.default_rng(seed)

        mujoco.mj_resetDataKeyframe(self.model, self.data, self._stand_key_id)
        self._apply_domain_randomization()

        # Tiny initial posture perturbation
        if self.domain_rand:
            self.data.qpos[7:] += self.rng.normal(0.0, 0.015, size=18)
            self.data.qpos[7:] = np.clip(self.data.qpos[7:], self.joint_lower, self.joint_upper)
        self.data.ctrl[:] = STAND_POSE_REV3.copy()
        mujoco.mj_forward(self.model, self.data)

        # Settle gently for 10 physics steps
        for _ in range(10):
            mujoco.mj_step(self.model, self.data)

        self.step_count = 0
        self.gait_cycle = float(self.rng.uniform(0.0, 1.0)) if self.domain_rand else 0.0

        if options and "cmd" in options:
            self.cmd_norm = np.array(options["cmd"], dtype=np.float64)
        else:
            self.cmd_norm = self._sample_command()

        self.prev_action = np.zeros(18, dtype=np.float64)
        self.prev_cmd_angles = STAND_POSE_REV3.copy()
        self.prev_cmd_delta = np.zeros(18, dtype=np.float64)
        self.held_lsc_angles = STAND_POSE_REV3.copy()
        self.last_lsc_time = -1e9

        enc = self.encoder_sim.reset(
            self.data.qpos[7:].copy(), sim_time=self.data.time, randomize_bias=self.domain_rand, rng=self.rng
        )
        self.prev_enc_angles = enc.copy()
        self.curr_enc_angles = enc.copy()
        self.curr_enc_vel = np.zeros(18, dtype=np.float64)

        return self._get_obs(), self._get_info()

    def _get_sensor_vec(self, sensor_id: int) -> np.ndarray:
        adr = self.model.sensor_adr[sensor_id]
        dim = self.model.sensor_dim[sensor_id]
        return self.data.sensordata[adr:adr + dim].copy()

    def _get_foot_contacts(self) -> np.ndarray:
        contacts = np.zeros(6, dtype=np.float64)
        for i, sid in enumerate(self._s_touch):
            val = float(self.data.sensordata[self.model.sensor_adr[sid]])
            contacts[i] = 1.0 if val > 0.2 else 0.0
        return contacts

    def _get_obs(self) -> np.ndarray:
        quat = self._get_sensor_vec(self._s_quat)
        if np.linalg.norm(quat) < 1e-6:
            quat = np.array([1.0, 0.0, 0.0, 0.0])
        grav_body = _quat_rotate_inverse(quat, np.array([0.0, 0.0, -1.0]))
        gyro = self._get_sensor_vec(self._s_gyro)
        linvel_world = self.data.qvel[0:3].copy()
        linvel_body = _quat_rotate_inverse(quat, linvel_world)

        # Slight IMU noise during domain randomization
        if self.domain_rand:
            gyro = gyro + self.rng.normal(0.0, 0.015, size=3)
            grav_body = grav_body + self.rng.normal(0.0, 0.005, size=3)

        contacts = self._get_foot_contacts()
        phase_feat = np.array([
            math.sin(2.0 * math.pi * self.gait_cycle),
            math.cos(2.0 * math.pi * self.gait_cycle),
        ])

        obs = np.concatenate([
            grav_body,                                  # 3
            gyro,                                       # 3
            linvel_body / 0.25,                         # 3 (normalized)
            self.cmd_norm,                              # 3
            self.curr_enc_angles - STAND_POSE_REV3,     # 18 (real 20 Hz ADS1115 encoder!)
            np.clip(self.curr_enc_vel / 6.28, -2.0, 2.0),  # 18
            self.prev_action,                           # 18
            contacts,                                   # 6
            phase_feat,                                 # 2
        ]).astype(np.float32)
        return obs

    def _get_info(self) -> dict:
        quat = self._get_sensor_vec(self._s_quat)
        linvel_body = _quat_rotate_inverse(quat, self.data.qvel[0:3].copy())
        gyro_body = self._get_sensor_vec(self._s_gyro)
        target_vx = self.cmd_norm[0] * MAX_CMD_VX_M_S
        target_vy = self.cmd_norm[1] * MAX_CMD_VY_M_S
        target_wz = self.cmd_norm[2] * MAX_CMD_WZ_RAD_S
        return {
            "cmd_norm": self.cmd_norm.copy(),
            "target_vel": np.array([target_vx, target_vy, target_wz]),
            "actual_vel": np.array([linvel_body[0], linvel_body[1], gyro_body[2]]),
            "base_height": float(self.data.qpos[2]),
            "encoder_voltages": self.encoder_sim.last_voltages,
        }

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=np.float64), -1.0, 1.0)
        self.step_count += 1

        # Advance gait cycle when moving
        moving = np.linalg.norm(self.cmd_norm) > 0.02
        if moving:
            self.gait_cycle = (self.gait_cycle + self.control_dt / self.cycle_time_s) % 1.0

        # Compute target joint angles
        if self.action_mode == "residual_ik":
            base_ik = compute_wave_delta_ik_rev3(
                float(self.cmd_norm[0]),
                float(self.cmd_norm[1]),
                float(self.cmd_norm[2]),
                self.gait_cycle,
                smooth_gait=self.smooth_gait,
            )
            desired = base_ik + action * self.residual_scale
        else:
            desired = STAND_POSE_REV3 + action * self.direct_scale

        # Layer 1: Motor Safety Governor absolute joint clamps (incl. 180° rl/rr!)
        clamped = np.clip(desired, self.joint_lower, self.joint_upper)

        # Layer 2: Motor Safety Governor rate-of-change limiter (0.20 rad/tick @ 50 Hz) + optional IIR & accel clamp
        max_d = self.max_delta_override if self.max_delta_override is not None else MAX_DELTA_PER_50HZ_TICK
        if self.joint_smooth_alpha < 1.0:
            clamped = self.prev_cmd_angles + self.joint_smooth_alpha * (clamped - self.prev_cmd_angles)
        delta = np.clip(clamped - self.prev_cmd_angles, -max_d, max_d)
        if self.max_accel_override is not None:
            prev_d = getattr(self, "prev_cmd_delta", np.zeros(18, dtype=np.float64))
            delta = prev_d + np.clip(delta - prev_d, -self.max_accel_override, self.max_accel_override)
            delta = np.clip(delta, -max_d, max_d)
        self.prev_cmd_delta = delta.copy()
        safe_cmd = np.clip(self.prev_cmd_angles + delta, self.joint_lower, self.joint_upper)
        self.prev_cmd_angles = safe_cmd

        # Optional LSC-32 10 Hz UART rate-limit + 1 us integer PWM quantization
        if self.use_lsc32_rate_limit:
            if (self.data.time - self.last_lsc_time) >= LSC_PERIOD_S - 1e-6:
                self.last_lsc_time = self.data.time
                self.held_lsc_angles = quantize_lsc32_rev3(safe_cmd)
            applied_cmd = self.held_lsc_angles
        else:
            applied_cmd = safe_cmd

        # Random gentle push disturbance in omni/stand modes for balance robustness
        if self.domain_rand and self.step_count % 150 == 75:
            push = self.rng.normal(0.0, 4.0, size=3)
            push[2] = 0.0
            self.data.xfrc_applied[1, :3] = push
        else:
            self.data.xfrc_applied[1, :3] = 0.0

        # Step physics (with optional 500 Hz linear substep interpolation for zero-staircase smoothness!)
        if self.interp_substeps and self.frame_skip > 1:
            start_ctrl = self.data.ctrl[:].copy()
            for si in range(1, self.frame_skip + 1):
                frac = si / float(self.frame_skip)
                self.data.ctrl[:] = start_ctrl + frac * (applied_cmd - start_ctrl)
                mujoco.mj_step(self.model, self.data)
        else:
            self.data.ctrl[:] = applied_cmd
            for _ in range(self.frame_skip):
                mujoco.mj_step(self.model, self.data)

        # Read ADS1115 + TCA9548A encoder feedback (20 Hz ZOH)
        self.prev_enc_angles = self.curr_enc_angles.copy()
        self.curr_enc_angles = self.encoder_sim.read(self.data.qpos[7:].copy(), self.data.time)
        # Smooth finite-difference encoder velocity
        raw_vel = (self.curr_enc_angles - self.prev_enc_angles) / self.control_dt
        self.curr_enc_vel = 0.7 * self.curr_enc_vel + 0.3 * raw_vel

        # Compute reward
        quat = self._get_sensor_vec(self._s_quat)
        if np.linalg.norm(quat) < 1e-6:
            quat = np.array([1.0, 0.0, 0.0, 0.0])
        grav_body = _quat_rotate_inverse(quat, np.array([0.0, 0.0, -1.0]))
        gyro_body = self._get_sensor_vec(self._s_gyro)
        linvel_body = _quat_rotate_inverse(quat, self.data.qvel[0:3].copy())
        base_z = float(self.data.qpos[2])

        target_vx = self.cmd_norm[0] * MAX_CMD_VX_M_S
        target_vy = self.cmd_norm[1] * MAX_CMD_VY_M_S
        target_wz = self.cmd_norm[2] * MAX_CMD_WZ_RAD_S

        # Velocity tracking (exponential kernels give clean gradients everywhere)
        lin_err_sq = (
            ((linvel_body[0] - target_vx) / 0.08) ** 2
            + ((linvel_body[1] - target_vy) / 0.05) ** 2
        )
        ang_err_sq = ((gyro_body[2] - target_wz) / 0.25) ** 2

        r_lin = 2.0 * math.exp(-lin_err_sq)
        r_ang = 1.2 * math.exp(-ang_err_sq)

        # Upright posture & target chassis height (188.9 mm)
        tilt_sq = grav_body[0] ** 2 + grav_body[1] ** 2
        r_upright = -3.0 * tilt_sq
        r_height = -12.0 * ((base_z - STAND_BASE_HEIGHT_M) ** 2)

        # Roll/pitch angular velocity damping (smooth camera/LiDAR platform!)
        r_ang_vel = -0.25 * (gyro_body[0] ** 2 + gyro_body[1] ** 2)

        # Electro-thermal Joule heat penalty: sum((tau / Kt)^2 * R_a)
        torques = self.data.actuator_force.copy()
        currents = torques / THERMAL_KT_NM_PER_A
        joule_watts = float(np.sum((currents ** 2) * THERMAL_R_ARMATURE_OHM))
        r_thermal = -0.015 * joule_watts

        # Action smoothness (protects gears & prevents LSC-32 jitter)
        act_rate_sq = float(np.sum((action - self.prev_action) ** 2))
        r_smooth = -0.04 * act_rate_sq
        r_act_mag = -0.01 * float(np.sum(action ** 2))

        # Pentapod stability bonus: reward keeping >= 4 feet planted
        contacts = self._get_foot_contacts()
        n_stance = float(np.sum(contacts))
        r_stability = 0.25 if n_stance >= 4.0 else -0.4

        # Small alive bonus
        r_alive = 0.4

        reward = (
            r_lin + r_ang + r_upright + r_height + r_ang_vel
            + r_thermal + r_smooth + r_act_mag + r_stability + r_alive
        )

        # Resample command mid-episode in omni mode for dynamic switching
        if self.movement_mode == "omni" and self.step_count % 250 == 0:
            self.cmd_norm = self._sample_command()

        # Termination: robot flipped or collapsed belly-down
        terminated = bool(grav_body[2] > -0.55 or base_z < 0.065 or base_z > 0.42)
        if terminated:
            reward -= 10.0

        truncated = bool(self.step_count >= self.max_steps)
        self.prev_action = action.copy()

        info = self._get_info()
        info.update({
            "joule_watts": joule_watts,
            "n_stance": n_stance,
            "tilt_deg": math.degrees(math.acos(max(-1.0, min(1.0, -grav_body[2])))),
            "r_lin": r_lin,
            "r_ang": r_ang,
            "r_thermal": r_thermal,
        })

        return self._get_obs(), float(reward), terminated, truncated, info

    def render(self):
        if self.render_mode == "rgb_array":
            if self._renderer is None:
                self._renderer = mujoco.Renderer(self.model, height=480, width=640)
            self._renderer.update_scene(self.data, camera="track_cam")
            return self._renderer.render()
        if self.render_mode == "human":
            if self._viewer is None:
                import mujoco.viewer as _mj_viewer
                self._viewer = _mj_viewer.launch_passive(self.model, self.data)
            self._viewer.sync()
        return None

    def close(self):
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
