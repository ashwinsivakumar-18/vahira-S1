cmake_minimum_required(VERSION 3.16)
project(vahira_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

find_package(ament_cmake REQUIRED)
foreach(dep IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

# ROS-free CANopen / CiA 402 core (unit-testable without hardware)
add_library(vahira_canopen STATIC
  src/socket_can.cpp
  src/canopen_master.cpp
  src/cia402.cpp
)
set_target_properties(vahira_canopen PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(vahira_canopen PUBLIC cxx_std_17)
target_include_directories(vahira_canopen PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

# ros2_control plugin
add_library(vahira_hardware SHARED src/vahira_system.cpp)
target_compile_features(vahira_hardware PUBLIC cxx_std_17)
target_link_libraries(vahira_hardware PUBLIC vahira_canopen)
ament_target_dependencies(vahira_hardware PUBLIC ${THIS_PACKAGE_INCLUDE_DEPENDS})

pluginlib_export_plugin_description_file(hardware_interface vahira_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS vahira_canopen vahira_hardware
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(PROGRAMS scripts/fake_cia402_drive.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cia402 test/test_cia402.cpp)
  target_link_libraries(test_cia402 vahira_canopen)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
