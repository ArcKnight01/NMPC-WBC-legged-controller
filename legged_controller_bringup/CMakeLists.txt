cmake_minimum_required(VERSION 3.8)
project(legged_controller_bringup)

find_package(ament_cmake REQUIRED)

# launch file and parameter profiles only; no code
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_package()
