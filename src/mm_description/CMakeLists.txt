cmake_minimum_required(VERSION 3.22)
project(mm_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf mjcf launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
