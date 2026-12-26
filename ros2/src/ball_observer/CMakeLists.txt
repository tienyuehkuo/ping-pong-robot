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

add_library(camera_model STATIC src/camera_model.cpp)
target_include_directories(camera_model PUBLIC include)
target_link_libraries(camera_model PUBLIC Eigen3::Eigen)

add_library(ball_finder STATIC src/ball_finder.cpp)
target_include_directories(ball_finder PUBLIC include)
target_link_libraries(ball_finder PUBLIC Eigen3::Eigen)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_camera_model test/test_camera_model.cpp)
  target_link_libraries(test_camera_model camera_model)
  ament_add_gtest(test_ball_finder test/test_ball_finder.cpp)
  target_link_libraries(test_ball_finder ball_finder)
  target_compile_definitions(test_ball_finder PRIVATE
    PICTURES="${CMAKE_CURRENT_SOURCE_DIR}/test/pictures/")
endif()

ament_package()
