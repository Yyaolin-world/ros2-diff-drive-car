cmake_minimum_required(VERSION 3.8)
project(my_bot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch description config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()