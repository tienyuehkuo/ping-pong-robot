cmake_minimum_required(VERSION 3.22.1)
project(ping_pong_gazebo_native LANGUAGES CXX)

# Jetty apt package names contain majors; its exported CMake names do not.
find_package(gz-sim 10 REQUIRED)
find_package(gz-transport 15 REQUIRED)
find_package(gz-msgs 12 REQUIRED)
find_package(gz-plugin 4 REQUIRED COMPONENTS register)
find_package(gz-physics 9 REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(REFERENCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../data/reference")
file(READ "${REFERENCE_DIR}/conti2026.json" PPS_CONTI_JSON)
file(READ "${REFERENCE_DIR}/spindoe_fit.json" PPS_SPINDOE_JSON)
execute_process(COMMAND "${Python3_EXECUTABLE}" -m ping_pong_sim.simulation.gazebo_physics_profile
  OUTPUT_VARIABLE BALL_CONTACT_JSON RESULT_VARIABLE PROFILE_RESULT OUTPUT_STRIP_TRAILING_WHITESPACE)
if(NOT PROFILE_RESULT EQUAL 0)
  message(FATAL_ERROR "Cannot load canonical Python world/contact profile")
endif()
configure_file(ball_aerodynamics_data.hh.in generated/ball_aerodynamics_data.hh @ONLY)
configure_file(ball_contact_data.hh.in generated/ball_contact_data.hh @ONLY)

add_library(ping_pong_gazebo_native SHARED gazebo_return_system.cc)
target_compile_features(ping_pong_gazebo_native PRIVATE cxx_std_17)
target_include_directories(ping_pong_gazebo_native PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
target_link_libraries(ping_pong_gazebo_native PRIVATE
  gz-sim::gz-sim
  gz-transport::gz-transport
  gz-msgs::gz-msgs
  gz-plugin::gz-plugin
  gz-physics::gz-physics
  nlohmann_json::nlohmann_json
)
include(CTest)
if(BUILD_TESTING)
  foreach(NAME ball_aerodynamics_parity ball_contact_parity)
    add_executable(${NAME} ${NAME}.cc)
    target_compile_features(${NAME} PRIVATE cxx_std_17)
    target_include_directories(${NAME} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated")
    target_link_libraries(${NAME} PRIVATE gz-sim::gz-sim nlohmann_json::nlohmann_json)
  endforeach()
  add_test(NAME aerodynamic_reference_parity COMMAND ball_aerodynamics_parity
    "${REFERENCE_DIR}/gazebo_aerodynamics_parity.json")
  add_test(NAME contact_reference_parity COMMAND ball_contact_parity
    "${REFERENCE_DIR}/gazebo_contact_parity.json")
  add_test(NAME native_ball_physics COMMAND "${Python3_EXECUTABLE}" -m
    ping_pong_sim.experiments.gazebo_native_physics_test
    --plugin-path "$<TARGET_FILE_DIR:ping_pong_gazebo_native>" --timeout 30)
  set_tests_properties(native_ball_physics PROPERTIES TIMEOUT 40)
endif()
install(TARGETS ping_pong_gazebo_native LIBRARY DESTINATION lib)
