cmake_minimum_required(VERSION 3.8)
project(t3_m4_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config models worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
