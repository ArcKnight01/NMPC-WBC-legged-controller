cmake_minimum_required(VERSION 3.8)
project(locomotion_reference)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)   # the static core libraries are linked into the shared node components
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)     # writes compile_commands.json so the editor can find the headers

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)   # vectors and matrices; headers in /usr/include/eigen3
# ROS packages, used only by the node components (the core libraries stay ROS-free)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)                  # composable nodes
find_package(rcl_interfaces REQUIRED)                     # parameter descriptors
find_package(builtin_interfaces REQUIRED)                 # the gait schedule's stamp
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(traversability_aware_legged_interfaces REQUIRED)   # GaitSchedule, published by gait_scheduler
find_package(grid_map_msgs REQUIRED)                      # the elevation map foothold_planner reads
find_package(grid_map_ros REQUIRED)                       # GridMap message -> grid_map::GridMap
find_package(grid_map_core REQUIRED)                      # see locomotion_reference_core below
find_package(pinocchio REQUIRED)                          # rigid-body kinematics from the URDF (swing leg inverse kinematics)
find_package(ament_index_cpp REQUIRED)                    # finds go2_description's URDF
find_package(Boost REQUIRED)                              # header-only boost::uuids (gait session ids)

set(NODE_DEPENDENCIES
  rclcpp rclcpp_components rcl_interfaces builtin_interfaces geometry_msgs nav_msgs sensor_msgs std_msgs
  traversability_aware_legged_interfaces grid_map_msgs grid_map_ros grid_map_core ament_index_cpp)

# the shared core: the contact schedule queries and the frame changes; plain C++ (Eigen), no ROS
add_library(locomotion_reference_core STATIC
  src/FrameTransforms.cpp
  src/GaitScheduleLookup.cpp)
target_include_directories(locomotion_reference_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(locomotion_reference_core PUBLIC Eigen3::Eigen)
# find_package( grid_map_core ) adds -DEIGEN_FUNCTORS_PLUGIN=grid_map_core/... to every target in this directory, so
# every target that includes Eigen also needs grid_map_core's headers (the core code itself does not use grid_map)
ament_target_dependencies(locomotion_reference_core PUBLIC grid_map_core)

# the gait scheduler core: the trot schedule; headers in include/locomotion_reference/gait_scheduler/
add_library(gait_scheduler_core STATIC
  src/gait_scheduler/TrotGait.cpp
  src/gait_scheduler/GaitSchedule.cpp)
target_link_libraries(gait_scheduler_core PUBLIC locomotion_reference_core)

# the foothold planner core: plain C++ (Eigen), no ROS; headers in include/locomotion_reference/foothold_planner/
add_library(foothold_planner_core STATIC
  src/foothold_planner/FootholdSelector.cpp
  src/foothold_planner/GroundPrior.cpp
  src/foothold_planner/RaibertHeuristics.cpp
  src/foothold_planner/TerrainMap.cpp)
target_link_libraries(foothold_planner_core PUBLIC locomotion_reference_core)

# the swing leg controller core: plain C++ (Eigen, Pinocchio), no ROS; headers in include/locomotion_reference/swing_leg_controller/
add_library(swing_leg_controller_core STATIC
  src/swing_leg_controller/LegKinematics.cpp
  src/swing_leg_controller/RobotKinematics.cpp
  src/swing_leg_controller/SwingLegController.cpp
  src/swing_leg_controller/SwingTrajectory.cpp)
target_link_libraries(swing_leg_controller_core PUBLIC locomotion_reference_core pinocchio::pinocchio)

# the ROS layer: message conversions shared by the nodes; headers in include/locomotion_reference/nodes/
add_library(message_conversions STATIC
  src/nodes/MessageConversions.cpp)
target_link_libraries(message_conversions PUBLIC foothold_planner_core swing_leg_controller_core)
ament_target_dependencies(message_conversions PUBLIC ${NODE_DEPENDENCIES})

# the nodes, as composable components; each also gets a standalone executable of the same name as before
add_library(gait_scheduler_component SHARED src/nodes/GaitScheduler.cpp)
target_link_libraries(gait_scheduler_component gait_scheduler_core message_conversions Boost::headers)
ament_target_dependencies(gait_scheduler_component ${NODE_DEPENDENCIES})
rclcpp_components_register_node(gait_scheduler_component
  PLUGIN "locomotion_reference::GaitScheduler"
  EXECUTABLE gait_scheduler)

add_library(foothold_planner_component SHARED src/nodes/FootholdPlanner.cpp)
target_link_libraries(foothold_planner_component foothold_planner_core message_conversions)
ament_target_dependencies(foothold_planner_component ${NODE_DEPENDENCIES})
rclcpp_components_register_node(foothold_planner_component
  PLUGIN "locomotion_reference::FootholdPlanner"
  EXECUTABLE foothold_planner)

add_library(swing_leg_controller_component SHARED src/nodes/SwingLegControllerNode.cpp)
target_link_libraries(swing_leg_controller_component swing_leg_controller_core message_conversions)
ament_target_dependencies(swing_leg_controller_component ${NODE_DEPENDENCIES})
rclcpp_components_register_node(swing_leg_controller_component
  PLUGIN "locomotion_reference::SwingLegControllerNode"
  EXECUTABLE swing_leg_controller)

# install the components (the executables are installed by rclcpp_components_register_node) and the configuration
install(TARGETS gait_scheduler_component foothold_planner_component swing_leg_controller_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS locomotion_reference_core foothold_planner_core swing_leg_controller_core message_conversions
  EXPORT export_locomotion_reference ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_locomotion_reference HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 pinocchio ${NODE_DEPENDENCIES})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # uncrustify cannot be told to keep this package's layout (spaces inside parentheses, aligned columns, two blank
  # lines inside a function body), so it is skipped rather than reformatting the code; flake8 ignores only those
  # style rules (flake8.ini)
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_flake8_CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/flake8.ini)
  # pep257 is added below instead, ignoring only the rules the launch files' docstring layout breaks: a module
  # docstring whose first line is the creation date (D400, D415), two blank lines after a function docstring (D202)
  # and no blank line after its last section (D413)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_pep257)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pep257 REQUIRED)
  ament_pep257(--add-ignore D202 D400 D413 D415)

  # unit tests of the ROS-free cores (gtest, no ROS running)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gait_schedule test/TestGaitSchedule.cpp)
  target_link_libraries(test_gait_schedule gait_scheduler_core)
  ament_add_gtest(test_terrain_map test/foothold_planner/TestTerrainMap.cpp)
  target_link_libraries(test_terrain_map foothold_planner_core)
  ament_add_gtest(test_raibert_heuristics test/foothold_planner/TestRaibertHeuristics.cpp)
  target_link_libraries(test_raibert_heuristics foothold_planner_core)
  ament_add_gtest(test_foothold_selector test/foothold_planner/TestFootholdSelector.cpp)
  target_link_libraries(test_foothold_selector foothold_planner_core swing_leg_controller_core)
  ament_add_gtest(test_ground_prior test/foothold_planner/TestGroundPrior.cpp)   # alg:lr-foot-ground-prior
  target_link_libraries(test_ground_prior foothold_planner_core)
  ament_add_gtest(test_message_conversions test/nodes/TestMessageConversions.cpp)   # layer choice of the grid map conversion
  target_link_libraries(test_message_conversions message_conversions)
  ament_add_gtest(test_swing_trajectory test/swing_leg_controller/TestSwingTrajectory.cpp)
  target_link_libraries(test_swing_trajectory swing_leg_controller_core)
  ament_add_gtest(test_leg_kinematics test/swing_leg_controller/TestLegKinematics.cpp)
  target_link_libraries(test_leg_kinematics swing_leg_controller_core)
  ament_add_gtest(test_robot_kinematics test/swing_leg_controller/TestRobotKinematics.cpp)
  target_link_libraries(test_robot_kinematics swing_leg_controller_core)
  ament_target_dependencies(test_robot_kinematics ament_index_cpp)   # finds go2_description's URDF
endif()

ament_package()
