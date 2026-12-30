# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("hexapod_ros2_description")
    slam_cfg = os.path.join(pkg, "config", "slam_toolbox_sim.yaml")
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, "launch", "gazebo_sim.launch.py")),
        launch_arguments={"rviz": "true"}.items(),
    )
    return LaunchDescription([
        gz_sim,
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[slam_cfg, {"use_sim_time": True}],
            output="screen",
        ),
    ])
