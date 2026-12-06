cmake_minimum_required(VERSION 3.8)
project(amr100_vslam)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
