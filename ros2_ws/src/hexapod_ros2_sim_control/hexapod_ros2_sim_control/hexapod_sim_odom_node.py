# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""ROS 2 Simulated Kinematic Odometry Node (odom -> base_footprint TF + /odom)."""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class HexapodSimOdomNode(Node):
    def __init__(self):
        super().__init__("hexapod_sim_odom_node")
        self.x = self.y = self.yaw = 0.0
        self.vx = self.vy = self.wz = 0.0
        self.dt = 0.02
        self.br = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, "/odom", 10)
        self.create_subscription(Twist, "/cmd_vel", self.cmd_cb, 10)
        self.create_timer(self.dt, self.tick)

    def cmd_cb(self, msg: Twist):
        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z

    def tick(self):
        now = self.get_clock().now().to_msg()
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        self.x += (self.vx * cy - self.vy * sy) * self.dt
        self.y += (self.vx * sy + self.vy * cy) * self.dt
        self.yaw += self.wz * self.dt
        qz, qw = math.sin(self.yaw * 0.5), math.cos(self.yaw * 0.5)

        tf = TransformStamped()
        tf.header.stamp = now
        tf.header.frame_id = "odom"
        tf.child_frame_id = "base_footprint"
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.br.sendTransform(tf)

        od = Odometry()
        od.header.stamp = now
        od.header.frame_id = "odom"
        od.child_frame_id = "base_footprint"
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = qz
        od.pose.pose.orientation.w = qw
        od.twist.twist.linear.x = self.vx
        od.twist.twist.linear.y = self.vy
        od.twist.twist.angular.z = self.wz
        self.pub.publish(od)


def main():
    rclpy.init()
    node = HexapodSimOdomNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
