#!/usr/bin/env python
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Connects /phantomx/safe_joint_states (output of motor_safety_governor.py)
to Gazebo /hexapod/<rev3_joint>_controller/command with the verified REV 3.0
axis sign convention (coxa +1, femur +1, tibia -1) from joint_state_urdf_bridge.py.
"""
import sys
_HERE = os.path.dirname(os.path.realpath(__file__))
_MUJOCO_DIR = os.path.abspath(os.path.join(_HERE, "..", "..", "..", "..", "mujoco_rl"))
if _MUJOCO_DIR not in sys.path:
    sys.path.insert(0, _MUJOCO_DIR)

import rospy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from hardware_params import LEGACY_TO_REV3, REV3_JOINTS


def main():
    rospy.init_node("gazebo_safe_command_bridge", anonymous=False)
    in_topic = rospy.get_param("~input_topic", "/phantomx/safe_joint_states")
    pubs = {
        jn: rospy.Publisher(f"/hexapod/{jn}_controller/command", Float64, queue_size=1)
        for jn in REV3_JOINTS
    }

    def cb(msg):
        for name, pos in zip(msg.name, msg.position):
            if name in LEGACY_TO_REV3:
                rev3_name, sgn = LEGACY_TO_REV3[name]
                pubs[rev3_name].publish(Float64(float(pos) * sgn))
            elif name in pubs:
                pubs[name].publish(Float64(float(pos)))

    rospy.Subscriber(in_topic, JointState, cb, queue_size=1)
    rospy.loginfo("gazebo_safe_command_bridge: %s -> /hexapod/*_controller/command", in_topic)
    rospy.spin()


if __name__ == "__main__":
    main()
