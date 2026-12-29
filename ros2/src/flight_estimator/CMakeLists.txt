cmake_minimum_required(VERSION 3.20)
project(flight_estimator)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ball_physics REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(node_tools REQUIRED)
find_package(ping_pong_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)

add_library(flight_fit STATIC src/flight_fit.cpp src/flight_tracker.cpp src/misses.cpp)
target_include_directories(flight_fit PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(flight_fit PUBLIC ball_physics::ball_physics Eigen3::Eigen)
# It ends up inside the node's shared library.
set_target_properties(flight_fit PROPERTIES POSITION_INDEPENDENT_CODE ON)

# A component: it can share a process with other nodes, or run alone as `flight_estimator`.
add_library(flight_estimator_node SHARED src/flight_estimator_node.cpp)
target_link_libraries(flight_estimator_node PUBLIC
  flight_fit
  ping_pong_interfaces::ping_pong_interfaces__rosidl_typesupport_cpp
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS})
target_link_libraries(flight_estimator_node PRIVATE
  node_tools::node_tools
  rclcpp_components::component)
rclcpp_components_register_node(flight_estimator_node
  PLUGIN "flight_estimator::FlightEstimatorNode"
  EXECUTABLE flight_estimator)
install(TARGETS flight_estimator_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test test_flight_fit test_flight_tracker test_misses)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} flight_fit)
  endforeach()
  ament_add_gtest(test_flight_estimator_node test/test_flight_estimator_node.cpp)
  target_link_libraries(test_flight_estimator_node flight_estimator_node)
endif()

ament_package()
