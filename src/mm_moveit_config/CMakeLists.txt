cmake_minimum_required(VERSION 3.22)
project(mm_moveit_config)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/arm_control_demo.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
