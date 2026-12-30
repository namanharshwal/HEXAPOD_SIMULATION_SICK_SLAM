cmake_minimum_required(VERSION 3.16)
project(hexapod_ros2_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf config rviz launch
  DESTINATION share/${PROJECT_NAME}
)
# meshes/ is populated by scripts/setup_ros2_meshes.sh (links to ros1_ws URDF meshes)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/meshes")
  install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME})
endif()
ament_package()
