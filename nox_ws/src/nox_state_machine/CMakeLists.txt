cmake_minimum_required(VERSION 3.16)
project(nox_state_machine)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nox_interfaces REQUIRED)

include_directories(include)

add_executable(autonomy_supervisor_node src/autonomy_supervisor_node.cpp)
ament_target_dependencies(autonomy_supervisor_node
  rclcpp
  rclcpp_action
  sensor_msgs
  geometry_msgs
  std_srvs
  nav2_msgs
  nox_interfaces
)

install(TARGETS autonomy_supervisor_node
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