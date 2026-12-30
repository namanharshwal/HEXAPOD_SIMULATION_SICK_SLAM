cmake_minimum_required(VERSION 3.0.2)
project(hexapod_gait_sim)
find_package(catkin REQUIRED)
catkin_package()
install(PROGRAMS
  scripts/spider_gait_engine.py
  scripts/imu_body_stabilizer.py
  scripts/motor_safety_governor.py
  scripts/joint_state_urdf_bridge.py
  scripts/spider_odometry.py
  scripts/mapping_filter.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
