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

add_library(racket_path STATIC
  src/racket_path.cpp src/racket_path_planner.cpp src/smooth_curve.cpp)
target_include_directories(racket_path PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(racket_path PUBLIC Eigen3::Eigen)
# It will end up inside a node's shared library.
set_target_properties(racket_path PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  foreach(test test_racket_path test_racket_path_planner test_smooth_curve)
    ament_add_gtest(${test} test/${test}.cpp)
    target_link_libraries(${test} racket_path)
  endforeach()
endif()

ament_package()
