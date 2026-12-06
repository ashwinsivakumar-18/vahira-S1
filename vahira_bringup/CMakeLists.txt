cmake_minimum_required(VERSION 3.8)
project(vahira_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/setup_can.sh DESTINATION lib/${PROJECT_NAME})

ament_package()
