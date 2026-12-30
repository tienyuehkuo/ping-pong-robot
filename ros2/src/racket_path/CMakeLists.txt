cmake_minimum_required(VERSION 3.20)
project(racket_path)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(node_tools REQUIRED)
find_package(ping_pong_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(racket_path STATIC
  src/racket_path.cpp src/racket_path_planner.cpp src/smooth_curve.cpp)
target_include_directories(racket_path PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(racket_path PUBLIC Eigen3::Eigen)
# It ends up inside the node's shared library.
set_target_properties(racket_path PROPERTIES POSITION_INDEPENDENT_CODE ON)

# A component: it can share a process with other nodes, or run alone as `racket_path_planner`.
add_library(racket_path_planner_node SHARED src/racket_path_planner_node.cpp)
target_link_libraries(racket_path_planner_node PUBLIC
  racket_path
  ping_pong_interfaces::ping_pong_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  ${trajectory_msgs_TARGETS})
target_link_libraries(racket_path_planner_node PRIVATE
  node_tools::node_tools
  rclcpp_components::component
  ${geometry_msgs_TARGETS})
rclcpp_components_register_node(racket_path_planner_node
  PLUGIN "racket_path::RacketPathPlannerNode"
  EXECUTABLE racket_path_planner)
install(TARGETS racket_path_planner_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test test_racket_path test_racket_loop test_racket_path_planner test_smooth_curve)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} racket_path)
  endforeach()
  ament_add_gtest(test_racket_path_planner_node test/test_racket_path_planner_node.cpp)
  target_link_libraries(test_racket_path_planner_node
    racket_path_planner_node ${geometry_msgs_TARGETS})
endif()

ament_package()
