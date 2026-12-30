cmake_minimum_required(VERSION 3.20)
project(ur15_with_racket)

find_package(ament_cmake REQUIRED)

install(DIRECTORY description DESTINATION share/${PROJECT_NAME})

ament_package()
