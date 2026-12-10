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
find_package(rclcpp_components REQUIRED)
find_package(rclpy REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ocs2_msgs REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED COMPONENTS system filesystem log_setup log)
set(WBC_DEPENDENCIES terrain_aware_legged_mpc locomotion_reference grid_map_ros grid_map_msgs grid_map_core traversability_aware_legged_interfaces
  ocs2_core ocs2_oc ocs2_centroidal_model ocs2_pinocchio_interface ocs2_ros_interfaces ament_index_cpp)
foreach(dependency IN LISTS WBC_DEPENDENCIES)
  find_package(${dependency} REQUIRED)
endforeach()
find_package(pinocchio REQUIRED)        # WBC model: M, b, J, A_G
find_package(qpoases_colcon REQUIRED)   # WBC weighted QP (qpOASES)

# --- C++ ROS 2 component
add_library(wbc_node_component SHARED src/WbcNode.cpp
  src/WbcConstraints.cpp src/WbcCost.cpp src/WbcQpAssembly.cpp src/WbcSampling.cpp src/WbcTick.cpp)
target_include_directories(wbc_node_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(wbc_node_component
  rclcpp rclcpp_components nav_msgs sensor_msgs std_msgs ocs2_msgs qpoases_colcon ${WBC_DEPENDENCIES})
target_link_libraries(wbc_node_component Eigen3::Eigen pinocchio::pinocchio)
rclcpp_components_register_nodes(wbc_node_component "terrain_aware_legged_wbc::WbcNode")
install(TARGETS wbc_node_component
  EXPORT export_wbc_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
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

ament_export_targets(export_wbc_node_component HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_components nav_msgs sensor_msgs std_msgs ocs2_msgs Eigen3 pinocchio qpoases_colcon ${WBC_DEPENDENCIES})

# --- C++ tests (gtest, no ROS running); TestWbcModel and TestWbcTick load the Go2 URDF from go2_description
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_wbc_mathematics test/TestWbcMathematics.cpp)
  target_link_libraries(test_wbc_mathematics wbc_node_component)
  ament_add_gtest(test_wbc_model test/TestWbcModel.cpp)
  target_link_libraries(test_wbc_model wbc_node_component)
  ament_add_gtest(test_wbc_tick test/TestWbcTick.cpp TIMEOUT 120)
  target_link_libraries(test_wbc_tick wbc_node_component)
endif()

ament_package()
