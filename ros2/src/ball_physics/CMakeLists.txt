cmake_minimum_required(VERSION 3.20)
project(ball_physics)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(flight_model STATIC src/flight_model.cpp)
target_include_directories(flight_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flight_model PUBLIC Eigen3::Eigen)
# It may end up inside another package's shared library.
set_target_properties(flight_model PROPERTIES POSITION_INDEPENDENT_CODE ON)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS flight_model EXPORT export_ball_physics ARCHIVE DESTINATION lib)
ament_export_targets(export_ball_physics HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_flight_model test/test_flight_model.cpp)
  target_link_libraries(test_flight_model flight_model)
endif()

ament_package()
