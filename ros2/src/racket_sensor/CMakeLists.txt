cmake_minimum_required(VERSION 3.20)
project(racket_sensor)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(node_tools REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(ping_pong_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(arm_shape STATIC src/arm_shape.cpp)
target_include_directories(arm_shape PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(arm_shape PUBLIC Eigen3::Eigen ${orocos_kdl_LIBRARIES})
target_link_libraries(arm_shape PRIVATE kdl_parser::kdl_parser)
# It ends up inside the node's shared library.
set_target_properties(arm_shape PROPERTIES POSITION_INDEPENDENT_CODE ON)

# A component: it can share a process with other nodes, or run alone as `racket_sensor`.
add_library(racket_sensor_node SHARED src/racket_sensor_node.cpp)
target_link_libraries(racket_sensor_node PUBLIC
  arm_shape
  ping_pong_interfaces::ping_pong_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS})
target_link_libraries(racket_sensor_node PRIVATE
  node_tools::node_tools
  rclcpp_components::component
  ${geometry_msgs_TARGETS})
rclcpp_components_register_node(racket_sensor_node
  PLUGIN "racket_sensor::RacketSensorNode"
  EXECUTABLE racket_sensor)
install(TARGETS racket_sensor_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_shape test/test_arm_shape.cpp)
  target_link_libraries(test_arm_shape arm_shape)
  ament_add_gtest(test_racket_sensor_node test/test_racket_sensor_node.cpp)
  target_link_libraries(test_racket_sensor_node racket_sensor_node)
endif()

ament_package()
