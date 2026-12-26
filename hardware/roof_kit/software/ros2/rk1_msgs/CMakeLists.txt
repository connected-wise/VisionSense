# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(rk1_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

file(GLOB interfaces RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} CONFIGURE_DEPENDS msg/*.msg srv/*.srv)
rosidl_generate_interfaces(${PROJECT_NAME} ${interfaces} DEPENDENCIES std_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
