# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
from setuptools import setup

package_name = "hexapod_ros2_sim_control"
setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Naman Harshwal (ETHICAL ROBOTICS)",
    maintainer_email="namanharshwal@users.noreply.github.com",
    description="ROS 2 simulation gait & odometry nodes for HEXAPOD_SIMULATION_SICK_SLAM",
    license="All Rights Reserved",
    entry_points={
        "console_scripts": [
            "hexapod_imu_gait_node = hexapod_ros2_sim_control.hexapod_imu_gait_node:main",
            "hexapod_sim_odom_node = hexapod_ros2_sim_control.hexapod_sim_odom_node:main",
        ],
    },
)
