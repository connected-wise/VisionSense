# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(rk1_radar LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(rk1_radar_core STATIC src/can_link.cpp src/target_cloud.cpp)
set_target_properties(rk1_radar_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rk1_radar_core PUBLIC include)
target_link_libraries(rk1_radar_core PUBLIC ${sensor_msgs_TARGETS})

add_library(rk1_radar_nodes SHARED src/radar_guard_node.cpp src/radar_sim_node.cpp)
target_link_libraries(rk1_radar_nodes PRIVATE rk1_radar_core rclcpp::rclcpp rclcpp_components::component
  diagnostic_updater::diagnostic_updater)
rclcpp_components_register_node(rk1_radar_nodes PLUGIN rk1_radar::RadarGuardNode EXECUTABLE radar_guard_node)
rclcpp_components_register_node(rk1_radar_nodes PLUGIN rk1_radar::RadarSimNode EXECUTABLE radar_sim_node)

install(TARGETS rk1_radar_nodes ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_radar test/test_radar.cpp TIMEOUT 60)
  target_link_libraries(test_radar rk1_radar_core)
  add_launch_test(test/test_radar_guard.launch.py TIMEOUT 120)
endif()

ament_package()
