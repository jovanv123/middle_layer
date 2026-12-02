cmake_minimum_required(VERSION 3.16)
project(forrest_bringup)

find_package(ament_cmake REQUIRED)

# Nothing to compile: just install the folders into share/forrest_bringup so launch files
# can find them with get_package_share_directory("forrest_bringup").
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})

ament_package()
