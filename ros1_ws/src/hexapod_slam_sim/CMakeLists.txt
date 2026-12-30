cmake_minimum_required(VERSION 3.0.2)
project(hexapod_slam_sim)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY launch param rviz maps pointcloud DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS
  scripts/octomap_bt_decoder.py
  scripts/generate_world_from_map.py
  scripts/map_and_pointcloud_publisher.py
  scripts/autonomous_waypoint_mission.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
