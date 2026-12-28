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

add_library(flight_fit STATIC src/flight_fit.cpp src/flight_tracker.cpp src/misses.cpp)
target_include_directories(flight_fit PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(flight_fit PUBLIC ball_physics::ball_physics Eigen3::Eigen)
# It will end up inside the node's shared library.
set_target_properties(flight_fit PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test test_flight_fit test_flight_tracker test_misses)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} flight_fit)
  endforeach()
endif()

ament_package()
