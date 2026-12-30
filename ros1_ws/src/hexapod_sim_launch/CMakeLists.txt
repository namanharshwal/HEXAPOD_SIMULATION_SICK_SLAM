cmake_minimum_required(VERSION 3.0.2)
project(hexapod_sim_launch)
find_package(catkin REQUIRED)
catkin_package()
install(PROGRAMS
  scripts/gazebo_safe_command_bridge.py
  scripts/sim_encoder_feedback.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
