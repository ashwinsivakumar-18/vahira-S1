cmake_minimum_required(VERSION 3.8)
project(vahira_simport)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config udev DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/vahira_drive_sim.py DESTINATION lib/${PROJECT_NAME})

ament_package()
