#!/usr/bin/env python
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Simulated ADS1115 + TCA9548A 16-bit I2C Encoder Feedback Node for Gazebo Simulation.
# Mirrors /hexapod/joint_states (REV 3.0) through the EXACT calibration endpoints
# from servo_feedback_reader.py (16-bit 125 uV/LSB, 20 Hz poll, 180 deg lr/rr femurs)
# and publishes /phantomx/real_joint_states (legacy convention) for full parity with hardware.
import sys
_HERE = os.path.dirname(os.path.realpath(__file__))
_MUJOCO_DIR = os.path.abspath(os.path.join(_HERE, "..", "..", "..", "..", "mujoco_rl"))
if _MUJOCO_DIR not in sys.path:
    sys.path.insert(0, _MUJOCO_DIR)

import numpy as np
import rospy
from sensor_msgs.msg import JointState
from encoder_sim import ADS1115EncoderSim
from hardware_params import REV3_JOINTS, REV3_TO_LEGACY


def main():
    rospy.init_node("sim_encoder_feedback_publisher", anonymous=False)
    rate_hz = float(rospy.get_param("~rate", 20.0))
    in_topic = rospy.get_param("~input_topic", "/hexapod/joint_states")
    out_topic = rospy.get_param("~output_topic", "/phantomx/real_joint_states")

    enc_sim = ADS1115EncoderSim(enabled=True, poll_hz=rate_hz)
    latest_rev3 = np.zeros(len(REV3_JOINTS), dtype=np.float64)
    received = [False]

    def cb(msg):
        name_pos = dict(zip(msg.name, msg.position))
        for i, jn in enumerate(REV3_JOINTS):
            if jn in name_pos:
                latest_rev3[i] = float(name_pos[jn])
        received[0] = True

    rospy.Subscriber(in_topic, JointState, cb, queue_size=1)
    pub = rospy.Publisher(out_topic, JointState, queue_size=10)

    rate = rospy.Rate(rate_hz)
    rospy.loginfo("sim_encoder_feedback_publisher: %s -> %s @ %.1f Hz (16-bit ADS1115 model)", in_topic, out_topic, rate_hz)
    while not rospy.is_shutdown():
        if received[0]:
            t = rospy.Time.now().to_sec()
            meas_rev3 = enc_sim.read(latest_rev3, t, force=True)
            js = JointState()
            js.header.stamp = rospy.Time.now()
            for i, jn in enumerate(REV3_JOINTS):
                old_name, sgn = REV3_TO_LEGACY[jn]
                js.name.append(old_name)
                js.position.append(float(meas_rev3[i] * sgn))
            js.velocity = [0.0] * len(REV3_JOINTS)
            js.effort = [0.0] * len(REV3_JOINTS)
            pub.publish(js)
        rate.sleep()


if __name__ == "__main__":
    main()
