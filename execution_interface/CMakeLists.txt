cmake_minimum_required(VERSION 3.8)
project(execution_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(traversability_aware_legged_interfaces REQUIRED)

add_executable(execution_interface src/execution_interface.cpp)
target_compile_features(execution_interface PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  execution_interface
  "rclcpp"
  "sensor_msgs"
  "std_msgs"
  "traversability_aware_legged_interfaces"
)

install(TARGETS execution_interface
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/connect_controller.sh DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # uncrustify keeps every ament rule except the ones that reject this package's layout (four-space indentation,
  # spaces inside brackets, aligned columns, braces on their own line, two blank lines inside a function, long lines);
  # uncrustify.cfg lists each changed option
  set(ament_cmake_uncrustify_ADDITIONAL_ARGS CONFIG_FILE ${CMAKE_CURRENT_SOURCE_DIR}/uncrustify.cfg MAX_LINE_LENGTH 0)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
