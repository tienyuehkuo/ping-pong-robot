cmake_minimum_required(VERSION 3.20)
project(ball_observer)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(node_tools REQUIRED)
find_package(ping_pong_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)

# The two libraries end up inside the node's shared library.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

add_library(camera_model STATIC src/camera_model.cpp)
target_include_directories(camera_model PUBLIC include)
target_link_libraries(camera_model PUBLIC Eigen3::Eigen)

add_library(ball_finder STATIC src/ball_finder.cpp)
target_include_directories(ball_finder PUBLIC include)
target_link_libraries(ball_finder PUBLIC Eigen3::Eigen)

# A component: it can share a process with other nodes, or run alone as `ball_observer`.
add_library(ball_observer_node SHARED src/ball_observer_node.cpp)
target_link_libraries(ball_observer_node PUBLIC
  camera_model
  ball_finder
  ping_pong_interfaces::ping_pong_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS})
target_link_libraries(ball_observer_node PRIVATE
  node_tools::node_tools
  rclcpp_components::component)
rclcpp_components_register_node(ball_observer_node
  PLUGIN "ball_observer::BallObserverNode"
  EXECUTABLE ball_observer)
install(TARGETS ball_observer_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_camera_model test/test_camera_model.cpp)
  target_link_libraries(test_camera_model camera_model)
  ament_add_gtest(test_ball_finder test/test_ball_finder.cpp)
  target_link_libraries(test_ball_finder ball_finder)
  target_compile_definitions(test_ball_finder PRIVATE
    PICTURES="${CMAKE_CURRENT_SOURCE_DIR}/test/pictures/")
  ament_add_gtest(test_ball_observer_node test/test_ball_observer_node.cpp)
  target_link_libraries(test_ball_observer_node ball_observer_node)
endif()

ament_package()
