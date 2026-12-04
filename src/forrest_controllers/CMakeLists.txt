cmake_minimum_required(VERSION 3.16)
project(forrest_controllers LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(forrest_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

add_library(forrest_controllers SHARED
  src/policy_controller.cpp
  src/state_machine.cpp)
target_include_directories(forrest_controllers PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(forrest_controllers PUBLIC
  forrest_core::forrest_core
  ament_index_cpp::ament_index_cpp
  controller_interface::controller_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
  ${geometry_msgs_TARGETS}
  ${std_msgs_TARGETS})

pluginlib_export_plugin_description_file(controller_interface forrest_controllers.xml)

# TODO (nice ROS 2 exercise): replace hand-declared parameters with generate_parameter_library
# (YAML -> typed, validated C++ params struct). It's what ros2_controllers uses.

install(DIRECTORY include/ DESTINATION include)
install(TARGETS forrest_controllers EXPORT export_forrest_controllers
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_forrest_controllers HAS_LIBRARY_TARGET)
ament_export_dependencies(ament_index_cpp controller_interface forrest_core pluginlib rclcpp rclcpp_lifecycle realtime_tools std_msgs geometry_msgs)

ament_package()
