cmake_minimum_required(VERSION 3.8)
project(drobot_nav2_plugins)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(dependencies
  rclcpp rclcpp_lifecycle pluginlib nav2_core nav2_util nav2_costmap_2d
  nav2_controller geometry_msgs nav_msgs std_msgs tf2_ros tf2_geometry_msgs)

add_library(drobot_nav2_plugins SHARED
  src/flight_mode.cpp
  src/mode_aware_controller.cpp
  src/mode_aware_progress_checker.cpp)
target_include_directories(drobot_nav2_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(drobot_nav2_plugins ${dependencies})

pluginlib_export_plugin_description_file(nav2_core plugins.xml)

install(TARGETS drobot_nav2_plugins
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/)
install(FILES plugins.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_flight_mode test/test_flight_mode.cpp)
  target_link_libraries(test_flight_mode drobot_nav2_plugins)
endif()

ament_export_include_directories(include)
ament_export_libraries(drobot_nav2_plugins)
ament_export_dependencies(${dependencies})
ament_package()
