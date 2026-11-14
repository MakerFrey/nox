cmake_minimum_required(VERSION 3.16)
project(nox_description)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

add_executable(joint_state_sim_bridge_node src/joint_state_sim_bridge_node.cpp)
ament_target_dependencies(joint_state_sim_bridge_node
  rclcpp
  sensor_msgs
  geometry_msgs
)

install(TARGETS
  joint_state_sim_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY urdf launch rviz config worlds
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()