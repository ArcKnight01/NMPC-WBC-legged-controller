cmake_minimum_required(VERSION 3.8)
project(terrain_aware_legged_wbc)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # writes build/terrain_aware_legged_wbc/compile_commands.json, which VSCode IntelliSense reads

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- dependencies (each one is in package.xml)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)

# --- C++: headers in include/terrain_aware_legged_wbc/*.hpp, sources in src/*.cpp.
# A C++ node gets its own lines here:
#   include_directories(include)
#   add_executable(cpp_executable src/cpp_node.cpp)
#   ament_target_dependencies(cpp_executable rclcpp)
#   install(TARGETS cpp_executable DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# --- Python: the module folder terrain_aware_legged_wbc/ is importable as
# "from terrain_aware_legged_wbc import ...". A Python node goes in scripts/ (starting with
# #!/usr/bin/env python3, chmod +x) and gets its own line here:
#   install(PROGRAMS scripts/py_node.py DESTINATION lib/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

# --- tests: building blocks are tested with no ROS running (pytest in test/, gtest for C++).
# When the first Python test exists, add ament_cmake_pytest and python3-pytest to package.xml and:
#   if(BUILD_TESTING)
#     find_package(ament_cmake_pytest REQUIRED)
#     ament_add_pytest_test(test_core test WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
#   endif()

ament_package()
