cmake_minimum_required(VERSION 3.8)
project(nmpc_autonomous_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

include_directories(include)

add_executable(ekf_node src/ekf_node.cpp)
ament_target_dependencies(ekf_node rclcpp nav_msgs geometry_msgs)

add_executable(nmpc_controller_node src/nmpc_controller_node.cpp)
ament_target_dependencies(nmpc_controller_node rclcpp nav_msgs geometry_msgs visualization_msgs)

install(TARGETS
  ekf_node
  nmpc_controller_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

ament_package()
