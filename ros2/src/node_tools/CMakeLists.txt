cmake_minimum_required(VERSION 3.20)
project(node_tools)

find_package(ament_cmake REQUIRED)
find_package(ball_physics REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)

# Only headers, so there is nothing to compile here.
add_library(node_tools INTERFACE)
target_include_directories(node_tools INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(node_tools INTERFACE
  ball_physics::ball_physics Eigen3::Eigen rclcpp::rclcpp)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS node_tools EXPORT export_node_tools)
ament_export_targets(export_node_tools)
ament_export_dependencies(ball_physics Eigen3 rclcpp)

ament_package()
