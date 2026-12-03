cmake_minimum_required(VERSION 3.8)
project(terrain_aware_legged_mpc)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # writes build/terrain_aware_legged_mpc/compile_commands.json, which VSCode IntelliSense reads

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
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ocs2_msgs REQUIRED)
find_package(swing_leg_controller REQUIRED)

# --- C++: headers in include/terrain_aware_legged_mpc/*.hpp, sources in src/*.cpp.
# A C++ node gets its own lines here:
#   include_directories(include)
#   add_executable(cpp_executable src/cpp_node.cpp)
#   ament_target_dependencies(cpp_executable rclcpp)
#   install(TARGETS cpp_executable DESTINATION lib/${PROJECT_NAME})

# MPC references: the ROS-free core library (Eigen only), then the node as a composable component plus the
# standalone executable mpc_reference_node
add_library(mpc_reference STATIC
  src/MotionReference.cpp
  src/ReferenceGenerator.cpp)
set_target_properties(mpc_reference PROPERTIES POSITION_INDEPENDENT_CODE ON)   # linked into the shared component
target_include_directories(mpc_reference PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mpc_reference PUBLIC Eigen3::Eigen)

add_library(mpc_reference_node_component SHARED
  src/MpcReferenceNode.cpp)
target_link_libraries(mpc_reference_node_component mpc_reference swing_leg_controller::swing_leg_controller)
ament_target_dependencies(mpc_reference_node_component
  rclcpp rclcpp_components geometry_msgs nav_msgs ocs2_msgs)
rclcpp_components_register_node(mpc_reference_node_component
  PLUGIN "terrain_aware_legged_mpc::MpcReferenceNode"
  EXECUTABLE mpc_reference_node)

install(TARGETS mpc_reference
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(TARGETS mpc_reference_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# --- Python: the module folder terrain_aware_legged_mpc/ is importable as
# "from terrain_aware_legged_mpc import ...". A Python node goes in scripts/ (starting with
# #!/usr/bin/env python3, chmod +x) and gets its own line here:
#   install(PROGRAMS scripts/py_node.py DESTINATION lib/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

# --- tests: building blocks are tested with no ROS running (pytest in test/, gtest for C++).
# When the first Python test exists, add ament_cmake_pytest and python3-pytest to package.xml and:
#   if(BUILD_TESTING)
#     find_package(ament_cmake_pytest REQUIRED)
#     ament_add_pytest_test(test_core test WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
#   endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_reference test/test_motion_reference.cpp)
  target_link_libraries(test_motion_reference mpc_reference)
  ament_add_gtest(test_reference_generator test/test_reference_generator.cpp)
  target_link_libraries(test_reference_generator mpc_reference swing_leg_controller::swing_leg_controller)
endif()

ament_package()
