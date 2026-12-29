cmake_minimum_required(VERSION 3.20)
project(swing_planner)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(ball_physics REQUIRED)

add_library(swing_planning STATIC src/hit_point.cpp src/shot_planner.cpp src/swing_solver.cpp)
target_include_directories(swing_planning PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(swing_planning PUBLIC ball_physics::ball_physics)
# It will end up inside a node's shared library.
set_target_properties(swing_planning PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test test_hit_point test_shot_planner test_swing_solver)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} swing_planning)
  endforeach()
endif()

ament_package()
