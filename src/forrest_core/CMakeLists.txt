cmake_minimum_required(VERSION 3.16)
project(forrest_core LANGUAGES CXX)

# forrest_core is plain C++: ament_cmake is only used so colcon can build/install it
# and so other packages can find_package(forrest_core). No rclcpp anywhere in here.
find_package(ament_cmake REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(forrest_core SHARED
  src/policy.cpp
  src/observation.cpp
)
target_include_directories(forrest_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# SHARED so the PRIVATE onnxruntime dependency stays inside libforrest_core.so. (As a static
# lib, downstream packages would get a bare -lonnxruntime they can't resolve.)
set_target_properties(forrest_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- ONNX Runtime ---------------------------------------------------------------
# Prebuilt ORT in <repo>/third_party/onnxruntime, installed by tools/install_onnxruntime.sh.
# Override with: colcon build --cmake-args -DONNXRUNTIME_ROOT=/some/other/path
set(ONNXRUNTIME_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/onnxruntime"
  CACHE PATH "ONNX Runtime root (contains include/ and lib/)")
if(NOT EXISTS "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so")
  message(FATAL_ERROR "libonnxruntime.so not found under ONNXRUNTIME_ROOT=${ONNXRUNTIME_ROOT}. "
                      "Run tools/install_onnxruntime.sh first.")
endif()

add_library(onnxruntime SHARED IMPORTED)
set_target_properties(onnxruntime PROPERTIES
  IMPORTED_LOCATION "${ONNXRUNTIME_ROOT}/lib/libonnxruntime.so"
  INTERFACE_INCLUDE_DIRECTORIES "${ONNXRUNTIME_ROOT}/include")

# PRIVATE: ORT types only appear in policy.cpp (pimpl), never in our public headers.
target_link_libraries(forrest_core PRIVATE onnxruntime)
# Let libforrest_core.so find libonnxruntime.so.1 at runtime without LD_LIBRARY_PATH.
set_target_properties(forrest_core PROPERTIES
  BUILD_RPATH "${ONNXRUNTIME_ROOT}/lib"
  INSTALL_RPATH "${ONNXRUNTIME_ROOT}/lib")

install(DIRECTORY include/ DESTINATION include)
# The policy ships with this package: package://forrest_core/models/policy.onnx
# env_cfg.json: the training sim's config for this policy (used by forrest_sim).
install(FILES ../../models/policy.onnx ../../models/env_cfg.json DESTINATION share/${PROJECT_NAME}/models)
install(TARGETS forrest_core EXPORT export_forrest_core
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_forrest_core HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_forrest_core
    test/test_policy.cpp
    test/test_observation.cpp
    # TODO: add test_gait_clock.cpp, test_state_machine.cpp, ...
  )
  target_link_libraries(test_forrest_core forrest_core)
  # Lets tests find models/ and golden data without hardcoding absolute paths.
  target_compile_definitions(test_forrest_core PRIVATE
    FORREST_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../models")
endif()

ament_package()
