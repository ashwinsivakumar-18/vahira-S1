cmake_minimum_required(VERSION 3.8)
project(amr100_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch worlds config rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
