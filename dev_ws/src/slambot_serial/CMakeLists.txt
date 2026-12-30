cmake_minimum_required(VERSION 3.16)
project(slambot_serial LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(slambot_serial SHARED hardware/slambot_system.cpp)
target_compile_features(slambot_serial PUBLIC cxx_std_17)
target_include_directories(slambot_serial PUBLIC
  $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/hardware/include>
  $<INSTALL_INTERFACE:include/slambot_serial>)
target_link_libraries(slambot_serial PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  serial)  # libserial

pluginlib_export_plugin_description_file(hardware_interface slambot_serial.xml)

install(DIRECTORY hardware/include/ DESTINATION include/slambot_serial)
install(TARGETS slambot_serial
  EXPORT export_slambot_serial
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_targets(export_slambot_serial HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()