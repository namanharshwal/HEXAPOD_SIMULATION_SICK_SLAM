# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("hexapod_ros2_description")
    xacro_file = os.path.join(pkg, "urdf", "hexapod_gz.urdf.xacro")
    bridge_cfg = os.path.join(pkg, "config", "gz_bridge.yaml")
    rviz_cfg = os.path.join(pkg, "rviz", "hexapod_ros2.rviz")

    # Resolve shared worlds/ directory relative to installed workspace or repo
    default_world = os.path.abspath(
        os.path.join(pkg, "..", "..", "..", "..", "..", "worlds", "hexapod_slam_lab.sdf")
    )
    if not os.path.exists(default_world):
        default_world = "empty.sdf"

    world = LaunchConfiguration("world")
    use_rviz = LaunchConfiguration("rviz")
    robot_desc = Command(["xacro ", xacro_file])

    gz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": ["-r ", world]}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("speed_profile", default_value="smooth"),
        gz_launch,
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
        ),
        Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-name", "hexapod_spider", "-topic", "robot_description", "-z", "0.22"],
            output="screen",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": bridge_cfg}],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["position_controller", "--controller-manager", "/controller_manager"],
        ),
        Node(
            package="hexapod_ros2_sim_control",
            executable="hexapod_imu_gait_node",
            parameters=[{"use_sim_time": True, "speed_profile": LaunchConfiguration("speed_profile")}],
            output="screen",
        ),
        Node(
            package="hexapod_ros2_sim_control",
            executable="hexapod_sim_odom_node",
            parameters=[{"use_sim_time": True}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_cfg],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(use_rviz),
        ),
    ])
