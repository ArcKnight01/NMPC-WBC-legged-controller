cmake_minimum_required(VERSION 3.8)
project(swing_leg_controller)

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
find_package(swing_leg_controller_interfaces REQUIRED)    # the gait schedule and swing references the node publishes

# the core library: plain C++, no ROS
# list every .cpp of the library here; headers are found through include/
add_library(${PROJECT_NAME} STATIC
  src/GaitScheduler.cpp
  src/GaitSwitcher.cpp
  src/LegKinematics.cpp
  src/RaibertHeuristics.cpp
  src/SwingTrajectory.cpp
  src/SwingLegController.cpp
  src/TerrainMap.cpp
  src/FootholdSelector.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC Eigen3::Eigen)   # adds the Eigen include path for this library and its users

# the ROS node: a composable node (shared library) plus a standalone executable, swing_leg_node, for debugging
add_library(swing_leg_node_component SHARED
  src/SwingLegNode.cpp)
target_link_libraries(swing_leg_node_component ${PROJECT_NAME})
ament_target_dependencies(swing_leg_node_component
  rclcpp rclcpp_components rcl_interfaces geometry_msgs nav_msgs sensor_msgs
  control_input_msgs swing_leg_controller_interfaces)
rclcpp_components_register_node(swing_leg_node_component
  PLUGIN "swing_leg_controller::SwingLegNode"
  EXECUTABLE swing_leg_node)

# install the headers, the library, and the gait configuration, and export the library
# so that other packages can use it with find_package( swing_leg_controller )
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(TARGETS swing_leg_node_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)   # packages that use this library also find Eigen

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

  # unit tests of the ROS-free library (gtest, no ROS running)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_terrain_map test/test_terrain_map.cpp)
  target_link_libraries(test_terrain_map ${PROJECT_NAME})
  ament_add_gtest(test_foothold_selector test/test_foothold_selector.cpp)
  target_link_libraries(test_foothold_selector ${PROJECT_NAME})
  ament_add_gtest(test_swing_trajectory test/test_swing_trajectory.cpp)
  target_link_libraries(test_swing_trajectory ${PROJECT_NAME})
  ament_add_gtest(test_gait_switcher test/test_gait_switcher.cpp)
  target_link_libraries(test_gait_switcher ${PROJECT_NAME})
endif()

ament_package()
