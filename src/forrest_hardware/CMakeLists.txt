cmake_minimum_required(VERSION 3.16)
project(forrest_hardware LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# A plugin is just a SHARED library that pluginlib dlopen()s at runtime.
add_library(forrest_hardware SHARED
  src/forrest_system.cpp
  src/transmission.cpp)
target_include_directories(forrest_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(forrest_hardware PUBLIC
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle)

# Registers forrest_hardware.xml with the hardware_interface plugin index.
# First argument = the package that defines the BASE class.
pluginlib_export_plugin_description_file(hardware_interface forrest_hardware.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS forrest_hardware EXPORT export_forrest_hardware
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_forrest_hardware HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_forrest_hardware test/test_transmission.cpp)
  target_link_libraries(test_forrest_hardware forrest_hardware)
endif()

ament_package()
