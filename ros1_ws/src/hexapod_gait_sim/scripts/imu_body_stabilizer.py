#!/usr/bin/env python
# -*- coding: utf-8 -*-
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Drop-in Bob-Free Smooth Pentapod Wave + Closed-Loop IMU Body Stabilizer
for the Spider Robot 18-DOF Hexapod REV 3.0 (Jetson Eagle 101, Ubuntu 18.04 / ROS Melodic).
Python 2.7 & 3.x compatible!

Features:
  - Eliminates the 15 mm rotation bobbing term from legacy spider_gait_engine.py!
  - C1 raised-cosine swing lift (0.5 * (1 - cos(2*pi*p))): zero slam at takeoff/touchdown
  - Loads verified speed profiles from speed_profiles_verified.json:
      ultra_calm (4.5 cm/s, 0.49° roll, 1.7 mm bob)
      smooth     (7.2 cm/s, 0.73° roll, 2.7 mm bob)  [DEFAULT]
      cruise    (10.4 cm/s, 1.04° roll, 3.9 mm bob)
      brisk     (13.6 cm/s, 0.54° roll, 3.8 mm bob)
  - Optional closed-loop IMU leveling on /imu/data (auto-falls back to bob-free open-loop IK
    if no IMU message is received within 0.5 s — safe on robots with or without IMU active!)
  - Publishes legacy JointState -> /phantomx/gui_commands -> motor_safety_governor_v2.py -> lsc32_hardware_bridge_v2.py
"""

from __future__ import print_function
import json
import math
import os
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState

PROFILE_ALIASES = {
    'ultra_calm': 'ULTRA_CALM_2.8s',
    'smooth':     'SMOOTH_2.0s',
}

# Legacy joint ordering & azimuths (exact spider_gait_engine.py compatibility)
LEG_ORDER = ['lf', 'lm', 'lr', 'rf', 'rm', 'rr']
LEGACY_LEG_THETA = {
    'rf': math.radians(45.0),
    'rm': math.radians(0.0),
    'rr': math.radians(-45.0),
    'lf': math.radians(135.0),
    'lm': math.radians(180.0),
    'lr': math.radians(225.0),
}
WAVE_OFFSETS = {
    'lf': 0.0 / 6.0,
    'rm': 1.0 / 6.0,
    'lr': 2.0 / 6.0,
    'rf': 3.0 / 6.0,
    'lm': 4.0 / 6.0,
    'rr': 5.0 / 6.0,
}
TRIPOD_OFFSETS = {
    'lf': 0.0, 'rm': 0.0, 'lr': 0.0,
    'rf': 0.5, 'lm': 0.5, 'rr': 0.5,
}
# Lever arms (x forward, y left, meters) in base_link frame for IMU leveling
LEG_XY = {
    'lf': ( 0.22 * math.cos(math.radians(45.0)),   0.22 * math.sin(math.radians(45.0))),
    'lm': ( 0.0,                                    0.22),
    'lr': ( 0.22 * math.cos(math.radians(135.0)),  0.22 * math.sin(math.radians(135.0))),
    'rf': ( 0.22 * math.cos(math.radians(-45.0)),  0.22 * math.sin(math.radians(-45.0))),
    'rm': ( 0.0,                                   -0.22),
    'rr': ( 0.22 * math.cos(math.radians(-135.0)), 0.22 * math.sin(math.radians(-135.0))),
}

# REV 3.0 stand pose in legacy convention: femur=+25°, tibia=-65° (vertical 0.00°)
STAND_FEMUR_RAD = math.radians(25.0)
STAND_TIBIA_LEGACY_RAD = math.radians(-65.0)
L_COXA = 0.054
L_THIGH = 0.066
L_TIBIA = 0.120
DEFAULT_STAND_Y = 0.12
DEFAULT_STAND_Z = 0.12
SWING_DUTY = 1.0 / 6.0


def clamp(v, lo, hi):
    return max(lo, min(hi, float(v)))


def solve_legacy_ik(x_in, y_in, z_in):
    d_in = math.sqrt(x_in * x_in + y_in * y_in) - L_COXA
    l_in = math.sqrt(d_in * d_in + z_in * z_in)
    l_in = min(l_in, L_THIGH + L_TIBIA - 0.001)
    alpha = math.atan2(z_in, d_in)
    v2 = (L_THIGH * L_THIGH + l_in * l_in - L_TIBIA * L_TIBIA) / (2.0 * L_THIGH * l_in)
    thigh = alpha - math.acos(clamp(v2, -1.0, 1.0))
    v = (L_THIGH * L_THIGH + L_TIBIA * L_TIBIA - l_in * l_in) / (2.0 * L_THIGH * L_TIBIA)
    tibia = -(math.pi - math.acos(clamp(v, -1.0, 1.0)))
    c1 = math.atan2(x_in, y_in)
    return c1, thigh, tibia


BASE_C1, BASE_THIGH, BASE_TIBIA = solve_legacy_ik(0.0, DEFAULT_STAND_Y, DEFAULT_STAND_Z)


def quat_to_rp_rad(qx, qy, qz, qw):
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.asin(clamp(sinp, -1.0, 1.0))
    return roll, pitch


class IMUBodyStabilizer(object):
    def __init__(self):
        rospy.init_node('imu_body_stabilizer', anonymous=False)
        here = os.path.dirname(os.path.abspath(__file__))
        profile_key = str(rospy.get_param('~speed_profile', 'smooth')).lower()
        default_json = os.path.join(here, '..', 'config', 'speed_profiles_verified.json')
        if not os.path.exists(default_json):
            default_json = os.path.join(here, 'speed_profiles_verified.json')
        json_path = rospy.get_param('~profiles_json', default_json)
        self.cfg = self._load_profile(json_path, profile_key)

        self.rate_hz = float(rospy.get_param('~rate_hz', 50.0))
        self.dt = 1.0 / self.rate_hz
        self.use_imu = bool(rospy.get_param('~use_imu', True))
        self.use_10hz_gains = bool(rospy.get_param('~use_10hz_gains', True))
        default_pid = self.cfg.get('imu_pid_10hz', self.cfg['imu_pid']) if self.use_10hz_gains else self.cfg['imu_pid']
        self.imu_kp = float(rospy.get_param('~imu_kp', default_pid['kp']))
        self.imu_kd = float(rospy.get_param('~imu_kd', default_pid['kd']))
        self.imu_ki = float(rospy.get_param('~imu_ki', default_pid['ki']))
        self.lookahead_s = float(rospy.get_param('~lookahead_s', self.cfg.get('lookahead_s', 0.10 if self.use_10hz_gains else 0.0)))
        self.gait = str(self.cfg.get('gait', 'wave')).lower()
        self.swing_duty = float(self.cfg.get('swing_duty', 0.50 if self.gait == 'tripod' else SWING_DUTY))
        self.offsets = TRIPOD_OFFSETS if self.gait == 'tripod' else WAVE_OFFSETS
        self.roll_offset = math.radians(float(rospy.get_param('~roll_offset_deg', 0.0)))
        self.pitch_offset = math.radians(float(rospy.get_param('~pitch_offset_deg', 0.0)))
        self.sign_roll = float(rospy.get_param('~imu_sign_roll', 1.0))
        self.sign_pitch = float(rospy.get_param('~imu_sign_pitch', 1.0))
        self.max_df_rad = float(rospy.get_param('~max_level_rad', 0.16))
        self.vel_alpha = float(rospy.get_param('~vel_alpha', 0.06))

        self.cmd_target = [0.0, 0.0, 0.0]
        self.cmd_curr = [0.0, 0.0, 0.0]
        self.cycle = 0.0
        self.last_cmd_time = rospy.Time.now()
        self.last_imu_time = rospy.Time(0)
        self.roll = 0.0
        self.pitch = 0.0
        self.gx = 0.0
        self.gy = 0.0
        self.int_r = 0.0
        self.int_p = 0.0

        self.joint_names = []
        for leg in LEG_ORDER:
            self.joint_names.extend(['j_c1_' + leg, 'j_thigh_' + leg, 'j_tibia_' + leg])
        self.prev_q = [v for _ in LEG_ORDER for v in (0.0, STAND_FEMUR_RAD, STAND_TIBIA_LEGACY_RAD)]
        self.prev_d = [0.0] * 18

        out_topic = rospy.get_param('~output_topic', '/phantomx/gui_commands')
        self.pub = rospy.Publisher(out_topic, JointState, queue_size=1)
        self.sub_cmd = rospy.Subscriber(rospy.get_param('~cmd_vel_topic', '/cmd_vel'), Twist, self.cmd_cb, queue_size=1)
        if self.use_imu:
            self.sub_imu = rospy.Subscriber(rospy.get_param('~imu_topic', '/imu/data'), Imu, self.imu_cb, queue_size=1)

        rospy.loginfo("IMU Body Stabilizer READY | profile=%s (cycle=%.2fs, fwd=%.1fcm/s) | IMU=%s -> %s",
                      self.cfg['name'], self.cfg['cycle_s'], self.cfg['fwd_cm_s'], self.use_imu, out_topic)

    def _load_profile(self, path, key):
        target_name = PROFILE_ALIASES.get(key, key)
        if os.path.exists(path):
            with open(path, 'r') as f:
                data = json.load(f)
            for p in data.get('profiles', []):
                if p.get('name', '').lower() == target_name.lower():
                    return p
        # Safe fallback matching SMOOTH_2.0s
        return {
            'name': 'SMOOTH_2.0s',
            'cycle_s': 2.0,
            'swing_h_m': 0.050,
            'stride_x_m': 0.045,
            'stride_y_m': 0.022,
            'stride_t_m': 0.040,
            'alpha_q': 0.28,
            'max_delta_rad': 0.032,
            'max_accel_rad': 0.010,
            'fwd_cm_s': 7.2,
            'imu_pid': {'kp': 2.6, 'kd': 0.12, 'ki': 6.0},
        }

    def cmd_cb(self, msg):
        self.last_cmd_time = rospy.Time.now()
        self.cmd_target = [
            clamp(msg.linear.x / 0.125, -1.0, 1.0),
            clamp(msg.linear.y / 0.050, -1.0, 1.0),
            clamp(msg.angular.z / 0.400, -1.0, 1.0),
        ]

    def imu_cb(self, msg):
        self.last_imu_time = rospy.Time.now()
        r, p = quat_to_rp_rad(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        self.roll = self.sign_roll * (r - self.roll_offset)
        self.pitch = self.sign_pitch * (p - self.pitch_offset)
        self.gx = self.sign_roll * msg.angular_velocity.x
        self.gy = self.sign_pitch * msg.angular_velocity.y

    def step(self):
        now = rospy.Time.now()
        if (now - self.last_cmd_time).to_sec() > 0.6:
            self.cmd_target = [0.0, 0.0, 0.0]

        for i in range(3):
            self.cmd_curr[i] += (self.cmd_target[i] - self.cmd_curr[i]) * self.vel_alpha

        vx, vy, vt = self.cmd_curr
        active = abs(vx) > 0.01 or abs(vy) > 0.01 or abs(vt) > 0.01
        if active:
            self.cycle = (self.cycle + self.dt / float(self.cfg['cycle_s'])) % 1.0

        imu_fresh = self.use_imu and ((now - self.last_imu_time).to_sec() < 0.5)
        if imu_fresh:
            self.int_r = clamp(self.int_r + self.roll * self.dt, -0.04, 0.04)
            self.int_p = clamp(self.int_p + self.pitch * self.dt, -0.04, 0.04)
        else:
            # Leak integrators smoothly to zero when IMU offline
            self.int_r *= 0.95
            self.int_p *= 0.95

        target = [0.0] * 18
        sample_cycle = (self.cycle + (self.lookahead_s / float(self.cfg['cycle_s']))) % 1.0 if active else self.cycle
        for li, leg in enumerate(LEG_ORDER):
            lc = (sample_cycle - self.offsets[leg]) % 1.0
            is_sw = lc < self.swing_duty
            ph = (lc / self.swing_duty) if is_sw else ((lc - self.swing_duty) / (1.0 - self.swing_duty))
            if active:
                sw = -math.cos(ph * math.pi) if is_sw else math.cos(ph * math.pi)
                lf = (0.5 * (1.0 - math.cos(2.0 * math.pi * ph)) * float(self.cfg['swing_h_m'])) if is_sw else 0.0
            else:
                sw = 0.0
                lf = 0.0
            dx = sw * (-vy) * float(self.cfg['stride_y_m'])
            dy = sw * vx * float(self.cfg['stride_x_m'])
            th = LEGACY_LEG_THETA[leg]
            ly = dx * math.cos(th) + dy * math.sin(th)
            lx = dx * (-math.sin(th)) + dy * math.cos(th) + sw * vt * float(self.cfg['stride_t_m'])
            c1, thk, tik = solve_legacy_ik(lx, DEFAULT_STAND_Y + ly, DEFAULT_STAND_Z - lf)

            df = 0.0
            if imu_fresh:
                leg_x, leg_y = LEG_XY[leg]
                dz_rp = (
                    -(self.imu_kp * self.roll + self.imu_kd * self.gx + self.imu_ki * self.int_r) * leg_y
                    + (self.imu_kp * self.pitch + self.imu_kd * self.gy + self.imu_ki * self.int_p) * leg_x
                )
                df = clamp(dz_rp / 0.081, -self.max_df_rad, self.max_df_rad)

            idx = li * 3
            target[idx + 0] = c1 - BASE_C1
            target[idx + 1] = STAND_FEMUR_RAD + (thk - BASE_THIGH) + df
            # Legacy tibia is NEGATIVE downward; +df on femur & +df on legacy tibia keeps tibia vertical!
            target[idx + 2] = STAND_TIBIA_LEGACY_RAD + (tik - BASE_TIBIA) + df

        # Smooth cascaded IIR + velocity + jerk/accel limiter
        aq = float(self.cfg['alpha_q'])
        md = float(self.cfg['max_delta_rad'])
        mdd = float(self.cfg['max_accel_rad'])
        out = [0.0] * 18
        for i in range(18):
            blended = self.prev_q[i] + aq * (target[i] - self.prev_q[i])
            d = clamp(blended - self.prev_q[i], -md, md)
            d = clamp(self.prev_d[i] + clamp(d - self.prev_d[i], -mdd, mdd), -md, md)
            self.prev_d[i] = d
            self.prev_q[i] = self.prev_q[i] + d
            out[i] = self.prev_q[i]

        js = JointState()
        js.header.stamp = now
        js.name = self.joint_names
        js.position = out
        self.pub.publish(js)

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        while not rospy.is_shutdown():
            self.step()
            rate.sleep()


if __name__ == '__main__':
    try:
        IMUBodyStabilizer().spin()
    except rospy.ROSInterruptException:
        pass
