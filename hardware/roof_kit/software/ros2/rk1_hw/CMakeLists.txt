# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(rk1_hw LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

# The protocol is generated in firmware/protocol. There is one copy of it, so it is taken from there.
get_filename_component(kit_default "${CMAKE_CURRENT_LIST_FILE}" REALPATH)
get_filename_component(kit_default "${kit_default}/../../../.." ABSOLUTE)
set(RK1_KIT_DIR "${kit_default}" CACHE PATH "Folder roof_kit, needed if this package was copied out of it")
set(protocol "${RK1_KIT_DIR}/firmware/protocol")
set(common "${RK1_KIT_DIR}/firmware/common")
if(NOT EXISTS "${protocol}/c/rk_proto.h" OR NOT EXISTS "${common}/src/rk_cobs.c")
  message(FATAL_ERROR "No firmware/protocol in ${RK1_KIT_DIR}. Set -DRK1_KIT_DIR=<path of roof_kit>")
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(diagnostic_updater REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rk1_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(rk1_protocol STATIC "${protocol}/c/rk_link.c" "${common}/src/rk_cobs.c" "${common}/src/rk_crc32.c")
target_include_directories(rk1_protocol SYSTEM PUBLIC "${protocol}/c" "${common}/include")
set_target_properties(rk1_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON C_STANDARD 11)

set(names "${CMAKE_CURRENT_BINARY_DIR}/generated/rk_names.hpp")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated")
add_custom_command(OUTPUT "${names}"
  COMMAND Python3::Interpreter "${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_names.py" "${protocol}/python/rk_proto.py" "${names}"
  DEPENDS scripts/gen_names.py "${protocol}/python/rk_proto.py" VERBATIM)

add_library(rk1_hw_core STATIC
  src/clock.cpp src/board_link.cpp src/convert.cpp src/rmc.cpp src/shutdown.cpp "${names}")
set_target_properties(rk1_hw_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(rk1_hw_core PUBLIC include "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(rk1_hw_core PUBLIC rk1_protocol
  ${geometry_msgs_TARGETS} ${rk1_msgs_TARGETS} ${sensor_msgs_TARGETS})

add_library(rk1_hw_nodes SHARED src/board_node.cpp src/power_node.cpp src/nav_node.cpp)
target_link_libraries(rk1_hw_nodes PRIVATE rk1_hw_core rclcpp::rclcpp rclcpp_components::component
  diagnostic_updater::diagnostic_updater ${std_srvs_TARGETS})
rclcpp_components_register_node(rk1_hw_nodes PLUGIN rk1_hw::PowerNode EXECUTABLE power_node)
rclcpp_components_register_node(rk1_hw_nodes PLUGIN rk1_hw::NavNode EXECUTABLE nav_node)

install(TARGETS rk1_hw_nodes ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# Simulator of both boards. It uses the Python side of the protocol, so C++ and Python check each other.
file(COPY "${CMAKE_CURRENT_SOURCE_DIR}/rk1_hw_sim" DESTINATION "${CMAKE_CURRENT_BINARY_DIR}/python" PATTERN "__pycache__" EXCLUDE)
configure_file("${protocol}/python/rk_proto.py" "${CMAKE_CURRENT_BINARY_DIR}/python/rk1_hw_sim/rk_proto.py" COPYONLY)
file(GLOB sim_sources CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/rk1_hw_sim/*.py")
foreach(f ${sim_sources})
  get_filename_component(n "${f}" NAME)
  configure_file("${f}" "${CMAKE_CURRENT_BINARY_DIR}/python/rk1_hw_sim/${n}" COPYONLY)
endforeach()
ament_python_install_package(rk1_hw_sim PACKAGE_DIR "${CMAKE_CURRENT_BINARY_DIR}/python/rk1_hw_sim")
install(PROGRAMS scripts/simulate_boards DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  foreach(t clock convert link rmc shutdown)
    ament_add_gtest(test_${t} test/test_${t}.cpp TIMEOUT 60)
    target_link_libraries(test_${t} rk1_hw_core)
  endforeach()
  foreach(t power_node nav_node power_service)
    add_launch_test(test/test_${t}.launch.py TIMEOUT 120)
  endforeach()
  ament_add_pytest_test(test_service_hold test/test_service_hold.py TIMEOUT 120)
endif()

ament_package()
