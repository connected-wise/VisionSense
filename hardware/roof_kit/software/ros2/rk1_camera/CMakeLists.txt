# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(rk1_camera LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(camera_calibration_parsers REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rk1_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(rk1_camera_core STATIC src/clocks.cpp src/image_ops.cpp src/sim_source.cpp src/trigger_matcher.cpp src/v4l2_source.cpp)
set_target_properties(rk1_camera_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rk1_camera_core PUBLIC include)
set_source_files_properties(src/image_ops.cpp PROPERTIES COMPILE_OPTIONS -O3)

add_library(rk1_camera_node SHARED src/camera_node.cpp)
target_link_libraries(rk1_camera_node PRIVATE rk1_camera_core rclcpp::rclcpp rclcpp_components::component
  camera_calibration_parsers::camera_calibration_parsers diagnostic_updater::diagnostic_updater ${rk1_msgs_TARGETS} ${sensor_msgs_TARGETS})
rclcpp_components_register_node(rk1_camera_node PLUGIN rk1_camera::CameraNode EXECUTABLE camera_node)

install(TARGETS rk1_camera_node ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(t core v4l2)
    ament_add_gtest(test_${t} test/test_${t}.cpp TIMEOUT 60)
    target_link_libraries(test_${t} rk1_camera_core ${sensor_msgs_TARGETS})
  endforeach()
  add_launch_test(test/test_camera_node.launch.py TIMEOUT 120)
  add_launch_test(test/test_clock_shift.launch.py TIMEOUT 120)
endif()

ament_package()
