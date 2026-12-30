cmake_minimum_required(VERSION 3.20)
project(ping_pong_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

# Turns each message file into C++ and Python types.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Flight.msg"
  "msg/SightLine.msg"
  "msg/Hit.msg"
  "msg/RacketState.msg"
  "msg/Target.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
