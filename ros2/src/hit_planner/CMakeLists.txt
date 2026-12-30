cmake_minimum_required(VERSION 3.20)
project(hit_planner)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ball_physics REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(node_tools REQUIRED)
find_package(ping_pong_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

add_library(hit_planning STATIC src/hit_point.cpp src/shot_planner.cpp src/hit_solver.cpp)
target_include_directories(hit_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(hit_planning PUBLIC ball_physics::ball_physics)
# It ends up inside the node's shared library.
set_target_properties(hit_planning PROPERTIES POSITION_INDEPENDENT_CODE ON)

# A component: it can share a process with other nodes, or run alone as `hit_planner`.
add_library(hit_planner_node SHARED src/hit_planner_node.cpp)
target_link_libraries(hit_planner_node PUBLIC
  hit_planning
  ping_pong_interfaces::ping_pong_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS})
target_link_libraries(hit_planner_node PRIVATE
  node_tools::node_tools
  rclcpp_components::component)
rclcpp_components_register_node(hit_planner_node
  PLUGIN "hit_planner::HitPlannerNode"
  EXECUTABLE hit_planner)
install(TARGETS hit_planner_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test test_hit_point test_shot_planner test_hit_solver)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} hit_planning)
  endforeach()
  ament_add_gtest(test_hit_planner_node test/test_hit_planner_node.cpp)
  target_link_libraries(test_hit_planner_node hit_planner_node)
endif()

ament_package()
