cmake_minimum_required(VERSION 3.22)
project(mm_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/odometry_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
