# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(rk1_bringup LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

# sensors.yaml and rk1.urdf are generated from the specification. There is one copy of them, so they are taken from there.
get_filename_component(kit_default "${CMAKE_CURRENT_LIST_FILE}" REALPATH)
get_filename_component(kit_default "${kit_default}/../../../.." ABSOLUTE)
set(RK1_KIT_DIR "${kit_default}" CACHE PATH "Folder roof_kit, needed if this package was copied out of it")
if(NOT EXISTS "${RK1_KIT_DIR}/software/sensors.yaml")
  message(FATAL_ERROR "No software/sensors.yaml in ${RK1_KIT_DIR}. Set -DRK1_KIT_DIR=<path of roof_kit>")
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rk1_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(rk1_health_core STATIC src/health.cpp)
set_target_properties(rk1_health_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rk1_health_core PUBLIC src)

add_library(rk1_bringup_nodes SHARED src/health_monitor_node.cpp src/lifecycle_keeper_node.cpp
  src/sim_lidar_node.cpp src/visionsense_adapter_node.cpp)
target_link_libraries(rk1_bringup_nodes PRIVATE rk1_health_core rclcpp::rclcpp rclcpp_components::component tf2_ros::tf2_ros
  ${diagnostic_msgs_TARGETS} ${geometry_msgs_TARGETS} ${lifecycle_msgs_TARGETS} ${rk1_msgs_TARGETS} ${sensor_msgs_TARGETS})
rclcpp_components_register_node(rk1_bringup_nodes PLUGIN rk1_bringup::HealthMonitorNode EXECUTABLE health_monitor)
rclcpp_components_register_node(rk1_bringup_nodes PLUGIN rk1_bringup::LifecycleKeeperNode EXECUTABLE lifecycle_keeper)
rclcpp_components_register_node(rk1_bringup_nodes PLUGIN rk1_bringup::SimLidarNode EXECUTABLE sim_lidar)
rclcpp_components_register_node(rk1_bringup_nodes PLUGIN rk1_bringup::VisionsenseAdapterNode EXECUTABLE visionsense_adapter)

install(TARGETS rk1_bringup_nodes ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(FILES "${RK1_KIT_DIR}/software/sensors.yaml" "${RK1_KIT_DIR}/software/rk1.urdf" DESTINATION share/${PROJECT_NAME})
ament_python_install_package(rk1_bringup)
# The heat rules are one file for the host services and for the nodes here.
ament_get_python_install_dir(python_dir)
install(FILES "${RK1_KIT_DIR}/software/linux/host/root/usr/lib/rk1/rk1_heat.py" DESTINATION "${python_dir}/rk1_bringup")
install(PROGRAMS scripts/recorder scripts/heat_guard DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_health test/test_health.cpp TIMEOUT 60)
  target_link_libraries(test_health rk1_health_core)
  ament_add_pytest_test(test_kit test/test_kit.py TIMEOUT 60)
  ament_add_pytest_test(test_lidar_heat test/test_lidar_heat.py TIMEOUT 60)
  foreach(t sim recorder heat_guard bridge)
    add_launch_test(test/test_${t}.launch.py TIMEOUT 180)
  endforeach()
endif()

ament_package()
