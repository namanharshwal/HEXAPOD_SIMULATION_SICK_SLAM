# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
ROS 2 (Humble / Jazzy / Kilted / Lyrical / Rolling) Bob-Free Smooth Pentapod Wave
+ Closed-Loop IMU Active Body Leveling Node (Simulation Only).

Publishes Float64MultiArray to /position_controller/commands in exact REV 3.0 joint order.
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray

LEGS = ["fl", "ml", "rl", "fr", "mr", "rr"]
LEG_TO_LEGACY = {"fl": "lf", "ml": "lm", "rl": "lr", "fr": "rf", "mr": "rm", "rr": "rr"}
LEGACY_THETA = {
    "rf": math.radians(45.0), "rm": math.radians(0.0), "rr": math.radians(-45.0),
    "lf": math.radians(135.0), "lm": math.radians(180.0), "lr": math.radians(225.0),
}
WAVE_OFFSETS = {"fl": 0.0 / 6.0, "mr": 1.0 / 6.0, "rl": 2.0 / 6.0, "fr": 3.0 / 6.0, "ml": 4.0 / 6.0, "rr": 5.0 / 6.0}
TRIPOD_OFFSETS = {"fl": 0.0, "mr": 0.0, "rl": 0.0, "fr": 0.5, "ml": 0.5, "rr": 0.5}
LEG_XY = {
    "fl": (0.22 * math.cos(math.radians(45.0)), 0.22 * math.sin(math.radians(45.0))),
    "ml": (0.0, 0.22),
    "rl": (0.22 * math.cos(math.radians(135.0)), 0.22 * math.sin(math.radians(135.0))),
    "fr": (0.22 * math.cos(math.radians(-45.0)), 0.22 * math.sin(math.radians(-45.0))),
    "mr": (0.0, -0.22),
    "rr": (0.22 * math.cos(math.radians(-135.0)), 0.22 * math.sin(math.radians(-135.0))),
}
PROFILES = {
    "ultra_calm":   dict(gait="wave",   duty=1.0 / 6.0, cycle_s=2.80, sh=0.048, sx=0.040, sy=0.020, st=0.036, aq=0.24, md=0.024, mdd=0.006, kp=2.8, kd=0.12, ki=6.0),
    "smooth":       dict(gait="wave",   duty=1.0 / 6.0, cycle_s=2.00, sh=0.050, sx=0.045, sy=0.022, st=0.040, aq=0.28, md=0.032, mdd=0.010, kp=2.6, kd=0.12, ki=6.0),
    "cruise":       dict(gait="wave",   duty=1.0 / 6.0, cycle_s=1.50, sh=0.050, sx=0.048, sy=0.024, st=0.042, aq=0.34, md=0.042, mdd=0.014, kp=2.6, kd=0.12, ki=6.0),
    "brisk":        dict(gait="wave",   duty=1.0 / 6.0, cycle_s=1.20, sh=0.048, sx=0.050, sy=0.024, st=0.042, aq=0.40, md=0.055, mdd=0.020, kp=2.6, kd=0.12, ki=6.0),
    "fast_tripod":  dict(gait="tripod", duty=0.50,      cycle_s=1.30, sh=0.045, sx=0.055, sy=0.026, st=0.046, aq=0.42, md=0.058, mdd=0.022, kp=2.4, kd=0.12, ki=5.5),
    "turbo_tripod": dict(gait="tripod", duty=0.50,      cycle_s=1.00, sh=0.042, sx=0.055, sy=0.026, st=0.046, aq=0.50, md=0.072, mdd=0.030, kp=1.4, kd=0.06, ki=2.5),
}

L_COXA, L_THIGH, L_TIBIA = 0.054, 0.066, 0.120
STAND_Y, STAND_Z = 0.12, 0.12
STAND_FEMUR, STAND_TIBIA = math.radians(25.0), math.radians(65.0)


def clamp(v, lo, hi):
    return max(lo, min(hi, float(v)))


def solve_ik(x_in, y_in, z_in):
    d = math.sqrt(x_in * x_in + y_in * y_in) - L_COXA
    l = min(math.sqrt(d * d + z_in * z_in), L_THIGH + L_TIBIA - 0.001)
    alpha = math.atan2(z_in, d)
    beta = math.acos(clamp((L_THIGH**2 + l**2 - L_TIBIA**2) / (2.0 * L_THIGH * l), -1.0, 1.0))
    gamma = math.acos(clamp((L_THIGH**2 + L_TIBIA**2 - l**2) / (2.0 * L_THIGH * L_TIBIA), -1.0, 1.0))
    return math.atan2(x_in, y_in), alpha - beta, -(math.pi - gamma)


BASE_C1, BASE_TH, BASE_TI = solve_ik(0.0, STAND_Y, STAND_Z)


class HexapodIMUGaitNode(Node):
    def __init__(self):
        super().__init__("hexapod_imu_gait_node")
        self.declare_parameter("speed_profile", "smooth")
        self.declare_parameter("use_imu", True)
        key = str(self.get_parameter("speed_profile").value).lower()
        self.cfg = PROFILES.get(key, PROFILES["smooth"])
        self.use_imu = bool(self.get_parameter("use_imu").value)

        self.dt = 0.02
        self.cmd_t = [0.0, 0.0, 0.0]
        self.cmd_c = [0.0, 0.0, 0.0]
        self.cycle = 0.0
        self.roll = self.pitch = self.gx = self.gy = 0.0
        self.int_r = self.int_p = 0.0
        self.last_cmd = self.get_clock().now()
        self.last_imu = None
        self.prev_q = [v for _ in LEGS for v in (0.0, STAND_FEMUR, STAND_TIBIA)]
        self.prev_d = [0.0] * 18

        self.pub = self.create_publisher(Float64MultiArray, "/position_controller/commands", 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        if self.use_imu:
            self.create_subscription(Imu, "/imu/data", self.imu_cb, 10)
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f"HEXAPOD_SIMULATION_SICK_SLAM ROS 2 IMU gait READY (profile={key}, gait={self.cfg['gait']})")

    def cmd_cb(self, msg: Twist):
        self.last_cmd = self.get_clock().now()
        self.cmd_t = [
            clamp(msg.linear.x / 0.125, -1.0, 1.0),
            clamp(msg.linear.y / 0.050, -1.0, 1.0),
            clamp(msg.angular.z / 0.400, -1.0, 1.0),
        ]

    def imu_cb(self, msg: Imu):
        self.last_imu = self.get_clock().now()
        qx, qy, qz, qw = msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w
        self.roll = math.atan2(2.0 * (qw * qx + qy * qz), 1.0 - 2.0 * (qx * qx + qy * qy))
        self.pitch = math.asin(clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0))
        self.gx = msg.angular_velocity.x
        self.gy = msg.angular_velocity.y

    def tick(self):
        now = self.get_clock().now()
        if (now - self.last_cmd).nanoseconds > 6e8:
            self.cmd_t = [0.0, 0.0, 0.0]
        for i in range(3):
            self.cmd_c[i] += (self.cmd_t[i] - self.cmd_c[i]) * 0.06
        vx, vy, vt = self.cmd_c
        active = abs(vx) > 0.01 or abs(vy) > 0.01 or abs(vt) > 0.01
        if active:
            self.cycle = (self.cycle + self.dt / self.cfg["cycle_s"]) % 1.0

        imu_ok = self.use_imu and self.last_imu is not None and (now - self.last_imu).nanoseconds < 5e8
        if imu_ok:
            self.int_r = clamp(self.int_r + self.roll * self.dt, -0.04, 0.04)
            self.int_p = clamp(self.int_p + self.pitch * self.dt, -0.04, 0.04)
        else:
            self.int_r *= 0.95
            self.int_p *= 0.95

        offs = TRIPOD_OFFSETS if self.cfg["gait"] == "tripod" else WAVE_OFFSETS
        duty = self.cfg["duty"]
        tgt = [0.0] * 18
        for li, leg in enumerate(LEGS):
            lc = (self.cycle - offs[leg]) % 1.0
            is_sw = lc < duty
            ph = (lc / duty) if is_sw else ((lc - duty) / (1.0 - duty))
            sw = (-math.cos(ph * math.pi) if is_sw else math.cos(ph * math.pi)) if active else 0.0
            lf = (0.5 * (1.0 - math.cos(2.0 * math.pi * ph)) * self.cfg["sh"]) if (is_sw and active) else 0.0
            dx = sw * (-vy) * self.cfg["sy"]
            dy = sw * vx * self.cfg["sx"]
            th = LEGACY_THETA[LEG_TO_LEGACY[leg]]
            ly = dx * math.cos(th) + dy * math.sin(th)
            lx = dx * (-math.sin(th)) + dy * math.cos(th) + sw * vt * self.cfg["st"]
            c1, thk, tik = solve_ik(lx, STAND_Y + ly, STAND_Z - lf)
            df = 0.0
            if imu_ok:
                lx0, ly0 = LEG_XY[leg]
                dz = -(self.cfg["kp"] * self.roll + self.cfg["kd"] * self.gx + self.cfg["ki"] * self.int_r) * ly0 \
                     + (self.cfg["kp"] * self.pitch + self.cfg["kd"] * self.gy + self.cfg["ki"] * self.int_p) * lx0
                df = clamp(dz / 0.081, -0.18, 0.18)
            i = li * 3
            tgt[i + 0] = clamp(c1 - BASE_C1, -0.349066, 0.349066)
            tgt[i + 1] = clamp(STAND_FEMUR + (thk - BASE_TH) + df, -1.13, 1.20)
            tgt[i + 2] = clamp(STAND_TIBIA - (tik - BASE_TI) - df, -0.10, 2.356194)

        out = [0.0] * 18
        for i in range(18):
            blended = self.prev_q[i] + self.cfg["aq"] * (tgt[i] - self.prev_q[i])
            d = clamp(blended - self.prev_q[i], -self.cfg["md"], self.cfg["md"])
            d = clamp(self.prev_d[i] + clamp(d - self.prev_d[i], -self.cfg["mdd"], self.cfg["mdd"]), -self.cfg["md"], self.cfg["md"])
            self.prev_d[i] = d
            self.prev_q[i] += d
            out[i] = self.prev_q[i]

        msg = Float64MultiArray()
        msg.data = out
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = HexapodIMUGaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
