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
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(ocs2_msgs REQUIRED)
find_package(traversability_aware_legged_interfaces REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
# ocs2_core links Boost::system/filesystem/log_setup/log but exports only "Boost", which defines none of them
find_package(Boost REQUIRED COMPONENTS system filesystem log_setup log)
set(OCS2_DEPENDS
  ocs2_core ocs2_oc ocs2_mpc ocs2_sqp ocs2_robotic_tools
  ocs2_pinocchio_interface ocs2_centroidal_model ocs2_legged_robot)
foreach(dependency IN ITEMS ${OCS2_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()

# --- C++ ROS 2 component
add_library(mpc_node_component SHARED src/MpcNode.cpp)
target_include_directories(mpc_node_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(mpc_node_component
  rclcpp rclcpp_components geometry_msgs nav_msgs sensor_msgs std_msgs builtin_interfaces
  ocs2_msgs traversability_aware_legged_interfaces ${OCS2_DEPENDS})
target_link_libraries(mpc_node_component Eigen3::Eigen)
rclcpp_components_register_nodes(mpc_node_component "terrain_aware_legged_mpc::MpcNode")
install(TARGETS mpc_node_component
  EXPORT export_mpc_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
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

ament_export_targets(export_mpc_node_component HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_components geometry_msgs nav_msgs sensor_msgs std_msgs
  builtin_interfaces ocs2_msgs traversability_aware_legged_interfaces Eigen3 ${OCS2_DEPENDS})

ament_package()
