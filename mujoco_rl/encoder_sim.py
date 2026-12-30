# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Realistic Simulator for the Robot's Proprietary I2C Encoder Feedback Chain:
  TCA9548A I2C Mux (0x70, channels 0,1,2,5,6,7)
  -> 6x ADS1115 16-bit ADCs (0x48, +/-4.096 V FSR, 125 uV/LSB, 860 SPS)
  -> 18 RDS3115 internal potentiometer wiper taps
  -> Exact per-joint calibration endpoints from servo_feedback_reader.py
  -> 20 Hz Zero-Order Hold (ZOH) mirroring real_feedback_publisher.py

Using this inside MuJoCo RL ensures the trained policy only relies on the
EXACT noisy, quantized, 20 Hz-sampled encoder feedback available on the real
hardware, making sim-to-real transfer reliable without modifying hardware code.
"""

import numpy as np
from hardware_params import (
    ADS_GAIN_FSR_V,
    ADS_LSB_V,
    ADS_RESOLUTION,
    ENCODER_CALIBRATION_LEGACY,
    ENCODER_POLL_HZ,
    REV3_JOINTS,
    REV3_TO_LEGACY,
)


class ADS1115EncoderSim:
    def __init__(
        self,
        enabled: bool = True,
        poll_hz: float = ENCODER_POLL_HZ,
        voltage_noise_std: float = 0.004,
        bias_std_rad: float = 0.008,
        rng: np.random.Generator | None = None,
    ):
        self.enabled = enabled
        self.poll_period = 1.0 / poll_hz if poll_hz > 0 else 0.0
        self.voltage_noise_std = voltage_noise_std
        self.bias_std_rad = bias_std_rad
        self.rng = rng or np.random.default_rng()

        self._v_min = np.zeros(len(REV3_JOINTS), dtype=np.float64)
        self._v_max = np.zeros(len(REV3_JOINTS), dtype=np.float64)
        self._t_min = np.zeros(len(REV3_JOINTS), dtype=np.float64)
        self._t_max = np.zeros(len(REV3_JOINTS), dtype=np.float64)
        self._signs = np.zeros(len(REV3_JOINTS), dtype=np.float64)

        for i, rev3_name in enumerate(REV3_JOINTS):
            old_name, sgn = REV3_TO_LEGACY[rev3_name]
            cal = ENCODER_CALIBRATION_LEGACY[old_name]
            self._v_min[i] = cal["v_min"]
            self._v_max[i] = cal["v_max"]
            self._t_min[i] = cal["theta_min"]
            self._t_max[i] = cal["theta_max"]
            self._signs[i] = sgn

        self._joint_bias_rad = np.zeros(len(REV3_JOINTS), dtype=np.float64)
        self._last_read_time = -1e9
        self._held_angles_rev3 = np.zeros(len(REV3_JOINTS), dtype=np.float64)
        self._last_voltages = np.zeros(len(REV3_JOINTS), dtype=np.float64)

    def reset(
        self,
        initial_qpos_rev3: np.ndarray,
        sim_time: float = 0.0,
        randomize_bias: bool = True,
        rng: np.random.Generator | None = None,
    ) -> np.ndarray:
        if rng is not None:
            self.rng = rng
        if randomize_bias and self.enabled and self.bias_std_rad > 0.0:
            self._joint_bias_rad = self.rng.normal(0.0, self.bias_std_rad, size=len(REV3_JOINTS))
        else:
            self._joint_bias_rad = np.zeros(len(REV3_JOINTS), dtype=np.float64)
        self._last_read_time = -1e9
        return self.read(initial_qpos_rev3, sim_time, force=True)

    def read(self, true_qpos_rev3: np.ndarray, sim_time: float, force: bool = False) -> np.ndarray:
        """Return measured REV 3.0 joint angles after potentiometer -> ADS1115 -> ZOH."""
        if not self.enabled:
            self._held_angles_rev3 = true_qpos_rev3.copy()
            return self._held_angles_rev3

        if not force and (sim_time - self._last_read_time) < self.poll_period:
            return self._held_angles_rev3

        self._last_read_time = sim_time

        # Convert true REV 3.0 angles -> legacy convention + mechanical wiper bias
        legacy_true = (true_qpos_rev3 + self._joint_bias_rad) * self._signs

        # Inverse calibration: angle -> potentiometer wiper voltage
        ratio = (legacy_true - self._t_min) / (self._t_max - self._t_min)
        ratio = np.clip(ratio, 0.0, 1.0)
        v_true = self._v_min + ratio * (self._v_max - self._v_min)

        # Analog wiper / I2C supply noise
        v_noisy = v_true + self.rng.normal(0.0, self.voltage_noise_std, size=v_true.shape)
        v_noisy = np.clip(v_noisy, 0.0, ADS_GAIN_FSR_V)

        # 16-bit signed ADS1115 quantization (125 uV/count)
        raw_counts = np.clip(np.round(v_noisy / ADS_LSB_V), -32768, 32767)
        v_quant = raw_counts * (ADS_GAIN_FSR_V / ADS_RESOLUTION)
        self._last_voltages = v_quant

        # Exact servo_feedback_reader.py voltage_to_angle linear map
        v_clamped = np.clip(v_quant, self._v_min, self._v_max)
        r_meas = (v_clamped - self._v_min) / (self._v_max - self._v_min)
        legacy_meas = self._t_min + r_meas * (self._t_max - self._t_min)

        # Map back to REV 3.0 frame
        self._held_angles_rev3 = legacy_meas * self._signs
        return self._held_angles_rev3

    @property
    def last_voltages(self) -> np.ndarray:
        return self._last_voltages.copy()
