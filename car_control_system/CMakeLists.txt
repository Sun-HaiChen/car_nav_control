cmake_minimum_required(VERSION 3.8)
project(car_control_system)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(include)

add_executable(global_racing_planner_node src/global_racing_planner_node.cpp)
ament_target_dependencies(global_racing_planner_node
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
)

add_executable(ackermann_controller_node src/ackermann_controller_node.cpp)
ament_target_dependencies(ackermann_controller_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  ackermann_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_executable(ackermann_cmd_vel_bridge_node src/ackermann_cmd_vel_bridge_node.cpp)
ament_target_dependencies(ackermann_cmd_vel_bridge_node
  rclcpp
  geometry_msgs
  sensor_msgs
  ackermann_msgs
)

add_library(ackermann_pure_pursuit_controller SHARED
  src/ackermann_pure_pursuit_controller.cpp
)
ament_target_dependencies(ackermann_pure_pursuit_controller
  rclcpp
  rclcpp_lifecycle
  nav_msgs
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  pluginlib
  tf2_ros
  tf2_geometry_msgs
)
pluginlib_export_plugin_description_file(nav2_core ackermann_controller_plugin.xml)

install(TARGETS
  global_racing_planner_node
  ackermann_controller_node
  ackermann_cmd_vel_bridge_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS
  ackermann_pure_pursuit_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  include/
  DESTINATION include/
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  ackermann_controller_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(ackermann_pure_pursuit_controller)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  nav_msgs
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  pluginlib
  tf2_ros
  tf2_geometry_msgs
)

ament_package()
