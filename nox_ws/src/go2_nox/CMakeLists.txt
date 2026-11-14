cmake_minimum_required(VERSION 3.16)
project(go2_nox)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nox_interfaces REQUIRED)

# Automatically enable Unitree ROS 2 SDK2 messages when ~/unitree_ros2 is sourced
find_package(unitree_go QUIET)
find_package(unitree_api QUIET)

include_directories(include)

add_executable(go2_hardware_bridge_node src/go2_hardware_bridge_node.cpp)

set(DEPS
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  nox_interfaces
)

if(unitree_go_FOUND AND unitree_api_FOUND)
  message(STATUS "[go2_nox] Found unitree_go and unitree_api: enabling real Go2 DDS support.")
  target_compile_definitions(go2_hardware_bridge_node PRIVATE HAS_UNITREE_ROS2)
  list(APPEND DEPS unitree_go unitree_api)
endif()

ament_target_dependencies(go2_hardware_bridge_node ${DEPS})

install(TARGETS go2_hardware_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()