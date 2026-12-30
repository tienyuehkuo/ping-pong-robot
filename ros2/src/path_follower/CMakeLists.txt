cmake_minimum_required(VERSION 3.20)
project(path_follower)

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

add_library(following STATIC src/follow.cpp src/path.cpp)
target_include_directories(following PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(following PUBLIC Eigen3::Eigen)
# It ends up inside the node's shared library.
set_target_properties(following PROPERTIES POSITION_INDEPENDENT_CODE ON)

# A component: it can share a process with other nodes, or run alone as `path_follower`.
add_library(path_follower_node SHARED src/path_follower_node.cpp)
target_link_libraries(path_follower_node PUBLIC
  following
  ping_pong_interfaces::ping_pong_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${trajectory_msgs_TARGETS})
target_link_libraries(path_follower_node PRIVATE
  node_tools::node_tools
  rclcpp_components::component)
rclcpp_components_register_node(path_follower_node
  PLUGIN "path_follower::PathFollowerNode"
  EXECUTABLE path_follower)
install(TARGETS path_follower_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test test_follow test_path)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} following)
  endforeach()
  ament_add_gtest(test_path_follower_node test/test_path_follower_node.cpp)
  target_link_libraries(test_path_follower_node path_follower_node)
endif()

ament_package()
