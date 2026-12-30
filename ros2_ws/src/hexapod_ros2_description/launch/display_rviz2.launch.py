# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("hexapod_ros2_description")
    urdf_path = os.path.join(pkg, "urdf", "hexapod_spider_description.urdf")
    if not os.path.exists(urdf_path):
        raise FileNotFoundError(
            "URDF/meshes not linked yet. Run: bash scripts/setup_ros2_meshes.sh"
        )
    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_desc = f.read()

    rviz_cfg = os.path.join(pkg, "rviz", "hexapod_ros2.rviz")
    gui = LaunchConfiguration("gui")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            condition=IfCondition(gui),
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            condition=UnlessCondition(gui),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_desc}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_cfg],
        ),
    ])
