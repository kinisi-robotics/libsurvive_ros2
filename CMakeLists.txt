# Copyright 2022 Andrew Symington
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

# Declare the minimum cmake version
cmake_minimum_required(VERSION 3.5)

# Set the project name
project(libsurvive_ros2)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# C++20 (std::format)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Set compile options
add_compile_options(-Wall -Wextra -Wpedantic)

# Find the core interface library. Upstream libsurvive is pinned and then
# patched with the series in patches/ (see patches/README.md): record-mode
# calibration freeze, OOTX channel-conflict reporting, the light-relock
# self-heal, USB transfer-callback fixes and upstream robustness and solver
# fixes. The patch step is idempotent (the checkout is reset to the pin
# first) so re-running the build is safe.
find_package(Git REQUIRED)
file(GLOB LIBSURVIVE_PATCHES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/patches/*.patch")
list(SORT LIBSURVIVE_PATCHES)
set(LIBSURVIVE_GIT_TAG 32cf62c52744fdc32003ef8169e8b81f6f31526b)
include(ExternalProject)
externalproject_add(libsurvive
  GIT_REPOSITORY https://github.com/cntools/libsurvive.git
  GIT_TAG ${LIBSURVIVE_GIT_TAG}
  PATCH_COMMAND ${GIT_EXECUTABLE} -C <SOURCE_DIR> checkout -q -f ${LIBSURVIVE_GIT_TAG}
    COMMAND ${GIT_EXECUTABLE} -C <SOURCE_DIR> apply --whitespace=nowarn ${LIBSURVIVE_PATCHES}
  CMAKE_ARGS
    -DCMAKE_INSTALL_PREFIX=${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install
    -DCMAKE_BUILD_TYPE=Release
)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Universally add this components includes
include_directories(include)

# Add the component
add_library(libsurvive_ros2_component SHARED
  src/component.cpp
  src/tracking_health.cpp)
add_dependencies(libsurvive_ros2_component libsurvive)
target_include_directories(libsurvive_ros2_component PUBLIC
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive/redist)
target_link_directories(libsurvive_ros2_component PUBLIC
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
target_link_libraries(libsurvive_ros2_component -lsurvive)
target_compile_definitions(libsurvive_ros2_component
  PRIVATE "COMPOSITION_BUILDING_DLL")
ament_target_dependencies(libsurvive_ros2_component
  rclcpp
  rclcpp_components
  diagnostic_msgs
  geometry_msgs
  sensor_msgs
  std_srvs
  tf2
  tf2_ros)
rclcpp_components_register_nodes(libsurvive_ros2_component "libsurvive_ros2::Component")

# Export the library path because the package installs libraries without exporting them
if(NOT WIN32)
  ament_environment_hooks(
    "${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
endif()

# Manually compose the component into a node
add_executable(libsurvive_ros2_node
  src/node.cpp)
target_link_libraries(libsurvive_ros2_node
  libsurvive_ros2_component)
ament_target_dependencies(libsurvive_ros2_node rclcpp)

# Install libsurvive
install(
  DIRECTORY
    ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/
  DESTINATION
    ${CMAKE_INSTALL_PREFIX}
)

# Install the component
install(
  TARGETS
    libsurvive_ros2_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Install the node
install(
  TARGETS
    libsurvive_ros2_node
  DESTINATION lib/${PROJECT_NAME})

# Install the shared things
install(
  DIRECTORY
    config
    launch
  DESTINATION share/${PROJECT_NAME})

# For testing only
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # The diagnostics logic is libsurvive-free so it can be driven with faked
  # callback timings; this test does not need the driver or hardware.
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tracking_health
    test/test_tracking_health.cpp
    src/tracking_health.cpp)
  target_include_directories(test_tracking_health PRIVATE include)

  # libsurvive's simple API after a device is destroyed (patches/0020); runs
  # libsurvive's dummy driver, no hardware.
  ament_add_gtest(test_simple_api_disconnect
    test/test_simple_api_disconnect.cpp
    APPEND_LIBRARY_DIRS ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
  add_dependencies(test_simple_api_disconnect libsurvive)
  target_include_directories(test_simple_api_disconnect PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include
    ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive
    ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive/redist)
  target_link_directories(test_simple_api_disconnect PRIVATE
    ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
  target_link_libraries(test_simple_api_disconnect -lsurvive)

  # The node's process lifecycle (init failure, libsurvive stopping), no hardware.
  ament_add_gtest(test_component_lifecycle
    test/test_component_lifecycle.cpp
    TIMEOUT 120
    APPEND_LIBRARY_DIRS ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
  target_link_libraries(test_component_lifecycle libsurvive_ros2_component)

  # The worker serves every tracker on each wake-up; libsurvive's dummy driver.
  ament_add_gtest(test_event_drain
    test/test_event_drain.cpp
    APPEND_LIBRARY_DIRS ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
  target_link_libraries(test_event_drain libsurvive_ros2_component)

  # freeze_calibration's checks and atomic config write; libsurvive's dummy driver.
  ament_add_gtest(test_freeze_calibration
    test/test_freeze_calibration.cpp
    APPEND_LIBRARY_DIRS ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
  target_link_libraries(test_freeze_calibration libsurvive_ros2_component)

  # IMU hook chain, IMU message, lighthouse TF filter; libsurvive's dummy driver.
  ament_add_gtest(test_component_helpers
    test/test_component_helpers.cpp
    APPEND_LIBRARY_DIRS ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
  target_link_libraries(test_component_helpers libsurvive_ros2_component)
endif()

# Export all include directories and declare the package
ament_export_include_directories(include)
ament_package()

