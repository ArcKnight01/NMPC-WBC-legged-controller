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
find_package(grid_map_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(ocs2_msgs REQUIRED)
find_package(traversability_aware_legged_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(pinocchio REQUIRED)   # included directly by the building blocks and the observation
# ocs2_core links Boost::system/filesystem/log_setup/log but exports only "Boost", which defines none of them
find_package(Boost REQUIRED COMPONENTS system filesystem log_setup log)
set(OCS2_DEPENDS
  ocs2_core ocs2_oc ocs2_mpc ocs2_sqp ocs2_robotic_tools
  ocs2_pinocchio_interface ocs2_centroidal_model ocs2_legged_robot ocs2_ros_interfaces)
foreach(dependency IN ITEMS ${OCS2_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()
find_package(locomotion_reference REQUIRED)   # SwingTrajectory: our swing curve for swing_trajectory_source locomotion_reference
find_package(grid_map_core REQUIRED)          # found again here: locomotion_reference's find_package( grid_map_core ) adds
                                              # -DEIGEN_FUNCTORS_PLUGIN=grid_map_core/... to every target in this directory,
get_target_property(grid_map_core_HEADER_DIRS grid_map_core::grid_map_core INTERFACE_INCLUDE_DIRECTORIES)
include_directories(${grid_map_core_HEADER_DIRS})   # so every target that includes Eigen needs grid_map_core's headers

# --- MPC core: observation, references, constraints, cost, prediction model, OCP and solver (no ROS messages)
add_library(mpc_core SHARED
  src/CentroidalObservation.cpp
  src/FrameRotations.cpp
  src/ReferenceManager.cpp
  src/ConstraintsManager.cpp
  src/FootholdRegionConstraints.cpp
  src/SwingCollisionConstraints.cpp
  src/CostManager.cpp
  src/PredictionModel.cpp
  src/OptimalControlProblem.cpp
  src/MpcSolver.cpp
  src/BuildingBlockTerms.cpp)
target_include_directories(mpc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(mpc_core ${OCS2_DEPENDS})
target_link_libraries(mpc_core Eigen3::Eigen pinocchio::pinocchio locomotion_reference::swing_leg_controller_core locomotion_reference::foothold_planner_core)

# --- C++ ROS 2 component: the node and the message conversions it uses
add_library(mpc_node_component SHARED src/MpcNode.cpp src/MessageConversions.cpp)
target_include_directories(mpc_node_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(mpc_node_component
  rclcpp rclcpp_components geometry_msgs grid_map_msgs grid_map_ros nav_msgs sensor_msgs std_msgs builtin_interfaces rcl_interfaces
  ament_index_cpp ocs2_msgs traversability_aware_legged_interfaces ${OCS2_DEPENDS})
target_link_libraries(mpc_node_component mpc_core Eigen3::Eigen locomotion_reference::message_conversions)
rclcpp_components_register_node(mpc_node_component
  PLUGIN "terrain_aware_legged_mpc::MpcNode"
  EXECUTABLE mpc_node)
install(TARGETS mpc_core mpc_node_component
  EXPORT export_mpc_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# --- MPC references (feat/mpc-references): ROS-free core library (Eigen only); the node and its generator test need
# swing_leg_controller (gait scheduler), so they build only when that package is found
add_library(mpc_reference STATIC
  src/MotionReference.cpp
  src/ReferenceGenerator.cpp)
set_target_properties(mpc_reference PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mpc_reference PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mpc_reference PUBLIC Eigen3::Eigen)
install(TARGETS mpc_reference
  EXPORT export_mpc_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)

find_package(swing_leg_controller QUIET)
if(swing_leg_controller_FOUND)
  add_library(mpc_reference_node_component SHARED src/MpcReferenceNode.cpp)
  target_link_libraries(mpc_reference_node_component mpc_reference swing_leg_controller::swing_leg_controller)
  ament_target_dependencies(mpc_reference_node_component rclcpp rclcpp_components geometry_msgs nav_msgs ocs2_msgs)
  rclcpp_components_register_node(mpc_reference_node_component
    PLUGIN "terrain_aware_legged_mpc::MpcReferenceNode"
    EXECUTABLE mpc_reference_node)
  install(TARGETS mpc_reference_node_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin)
else()
  message(STATUS "swing_leg_controller not found: mpc_reference_node is not built")
endif()
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# --- Python: the module folder terrain_aware_legged_mpc/ is importable as
# "from terrain_aware_legged_mpc import ...". A Python node goes in scripts/ (starting with
# #!/usr/bin/env python3, chmod +x) and gets its own line here:
#   install(PROGRAMS scripts/py_node.py DESTINATION lib/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})

# --- tests: building blocks are tested with no ROS running (pytest in test/, gtest for C++).
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_reference_manager test/TestReferenceManager.cpp)
  target_link_libraries(test_reference_manager mpc_core)
  ament_add_gtest(test_constraints_and_cost test/TestConstraintsAndCost.cpp)
  target_link_libraries(test_constraints_and_cost mpc_core)
  # these two load the Go2 URDF from go2_description
  ament_add_gtest(test_centroidal_observation test/TestCentroidalObservation.cpp)
  target_link_libraries(test_centroidal_observation mpc_core)
  ament_target_dependencies(test_centroidal_observation ament_index_cpp)
  ament_add_gtest(test_prediction_model test/TestPredictionModel.cpp)
  target_link_libraries(test_prediction_model mpc_core)
  ament_target_dependencies(test_prediction_model ament_index_cpp)
  ament_add_gtest(test_building_block_terms test/TestBuildingBlockTerms.cpp)
  target_link_libraries(test_building_block_terms mpc_core)
  ament_target_dependencies(test_building_block_terms ament_index_cpp)
  ament_add_gtest(test_frame_rotations test/TestFrameRotations.cpp)
  target_link_libraries(test_frame_rotations mpc_core)
  ament_add_gtest(test_message_conversions test/TestMessageConversions.cpp)
  target_link_libraries(test_message_conversions mpc_node_component)
  # the whole MPC; the first run generates the CppAD libraries in $HOME/ocs2_cpp_ad/terrain_aware_legged_mpc
  ament_add_gtest(test_mpc_solve test/TestMpcSolve.cpp TIMEOUT 3600)
  target_link_libraries(test_mpc_solve mpc_core)
  ament_target_dependencies(test_mpc_solve ament_index_cpp)
  ament_add_gtest(test_motion_reference test/test_motion_reference.cpp)
  target_link_libraries(test_motion_reference mpc_reference)
  if(swing_leg_controller_FOUND)
    ament_add_gtest(test_reference_generator test/test_reference_generator.cpp)
    target_link_libraries(test_reference_generator mpc_reference swing_leg_controller::swing_leg_controller)
  endif()
endif()
# When the first Python test exists, add ament_cmake_pytest and python3-pytest to package.xml and:
#   if(BUILD_TESTING)
#     find_package(ament_cmake_pytest REQUIRED)
#     ament_add_pytest_test(test_core test WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
#   endif()

ament_export_targets(export_mpc_node_component HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_components geometry_msgs grid_map_msgs grid_map_ros nav_msgs sensor_msgs std_msgs
  builtin_interfaces rcl_interfaces ament_index_cpp ocs2_msgs traversability_aware_legged_interfaces Eigen3 ${OCS2_DEPENDS})

ament_package()
