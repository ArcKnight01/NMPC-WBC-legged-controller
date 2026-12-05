cmake_minimum_required(VERSION 3.8)
project(locomotion_reference)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)   # the static library is linked into a shared controller plugin later
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)     # writes compile_commands.json so the editor can find the headers

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)   # vectors and matrices; headers in /usr/include/eigen3
# ROS packages, used only by the node wrapper (the core library stays ROS-free)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_input_msgs REQUIRED)                 # the operator's walk and stand commands
find_package(std_msgs REQUIRED)
find_package(traversability_aware_legged_interfaces REQUIRED)   # GaitSchedule, published by gait_scheduler
find_package(grid_map_msgs REQUIRED)                      # the elevation map footholds_planner reads
find_package(grid_map_ros REQUIRED)                       # GridMap message -> grid_map::GridMap
find_package(grid_map_core REQUIRED)                      # see footholds_planner_core below
find_package(pinocchio REQUIRED)                          # rigid-body kinematics from the URDF (swing leg inverse kinematics)
find_package(ament_index_cpp REQUIRED)                    # finds go2_description's URDF

# the gait scheduler node
add_executable(gait_scheduler src/gait_scheduler.cpp)
ament_target_dependencies(gait_scheduler
  rclcpp std_msgs sensor_msgs traversability_aware_legged_interfaces)

# the footholds planner core: plain C++ (Eigen), no ROS; headers in include/locomotion_reference/footholds_planner/
add_library(footholds_planner_core STATIC
  src/footholds_planner/FootholdSelector.cpp
  src/footholds_planner/RaibertHeuristics.cpp
  src/footholds_planner/TerrainMap.cpp)
target_include_directories(footholds_planner_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(footholds_planner_core PUBLIC Eigen3::Eigen)
# find_package( grid_map_core ) adds -DEIGEN_FUNCTORS_PLUGIN=grid_map_core/... to every target in this directory, so
# every target that includes Eigen also needs grid_map_core's headers (the core code itself does not use grid_map)
ament_target_dependencies(footholds_planner_core PUBLIC grid_map_core)

# the footholds planner node
add_executable(footholds_planner src/footholds_planner.cpp)
target_link_libraries(footholds_planner footholds_planner_core)
ament_target_dependencies(footholds_planner
  rclcpp geometry_msgs nav_msgs std_msgs grid_map_msgs grid_map_ros traversability_aware_legged_interfaces)

# the swing leg controller core: plain C++ (Eigen, Pinocchio), no ROS; headers in include/locomotion_reference/swing_leg_controller/
add_library(swing_leg_controller_core STATIC
  src/swing_leg_controller/LegKinematics.cpp
  src/swing_leg_controller/RobotKinematics.cpp
  src/swing_leg_controller/SwingLegController.cpp
  src/swing_leg_controller/SwingTrajectory.cpp)
target_include_directories(swing_leg_controller_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(swing_leg_controller_core PUBLIC Eigen3::Eigen pinocchio::pinocchio)
ament_target_dependencies(swing_leg_controller_core PUBLIC grid_map_core)   # the Eigen plugin define, as above

# the swing leg controller node
add_executable(swing_leg_controller src/swing_leg_controller.cpp)
target_link_libraries(swing_leg_controller swing_leg_controller_core)
ament_target_dependencies(swing_leg_controller
  rclcpp ament_index_cpp nav_msgs sensor_msgs std_msgs traversability_aware_legged_interfaces)

# install the executables and the configuration
install(TARGETS gait_scheduler footholds_planner swing_leg_controller DESTINATION lib/${PROJECT_NAME})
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
  ament_lint_auto_find_test_dependencies()

  # unit tests of the ROS-free cores (gtest, no ROS running)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_terrain_map test/footholds_planner/test_terrain_map.cpp)
  target_link_libraries(test_terrain_map footholds_planner_core)
  ament_add_gtest(test_foothold_selector test/footholds_planner/test_foothold_selector.cpp)
  target_link_libraries(test_foothold_selector footholds_planner_core swing_leg_controller_core)
  ament_add_gtest(test_swing_trajectory test/swing_leg_controller/test_swing_trajectory.cpp)
  target_link_libraries(test_swing_trajectory swing_leg_controller_core)
  ament_add_gtest(test_robot_kinematics test/swing_leg_controller/test_robot_kinematics.cpp)
  target_link_libraries(test_robot_kinematics swing_leg_controller_core)
  ament_target_dependencies(test_robot_kinematics ament_index_cpp)   # finds go2_description's URDF
endif()

ament_package()
