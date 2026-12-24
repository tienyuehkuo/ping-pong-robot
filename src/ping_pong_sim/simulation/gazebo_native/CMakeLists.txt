cmake_minimum_required(VERSION 3.22.1)
project(ping_pong_gazebo_native LANGUAGES CXX)

# Jetty apt package names contain majors; its exported CMake names do not.
find_package(gz-sim 10 REQUIRED)
find_package(gz-transport 15 REQUIRED)
find_package(gz-msgs 12 REQUIRED)
find_package(gz-plugin 4 REQUIRED COMPONENTS register)
find_package(nlohmann_json REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_library(ping_pong_gazebo_native SHARED gazebo_return_system.cc)
target_compile_features(ping_pong_gazebo_native PRIVATE cxx_std_17)
target_link_libraries(ping_pong_gazebo_native PRIVATE
  gz-sim::gz-sim
  gz-transport::gz-transport
  gz-msgs::gz-msgs
  gz-plugin::gz-plugin
  nlohmann_json::nlohmann_json
)
include(CTest)
if(BUILD_TESTING)
  add_test(NAME native_ball_physics COMMAND "${Python3_EXECUTABLE}" -m
    ping_pong_sim.experiments.gazebo_native_physics_test
    --plugin-path "$<TARGET_FILE_DIR:ping_pong_gazebo_native>" --timeout 30)
  set_tests_properties(native_ball_physics PROPERTIES TIMEOUT 40)
endif()
install(TARGETS ping_pong_gazebo_native LIBRARY DESTINATION lib)
