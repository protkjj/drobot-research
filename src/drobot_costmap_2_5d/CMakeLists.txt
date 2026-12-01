cmake_minimum_required(VERSION 3.8)
project(drobot_costmap_2_5d)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(dependencies
  rclcpp
  nav2_costmap_2d
  nav2_util
  sensor_msgs
  nav_msgs
  geometry_msgs
  pluginlib
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_library(elevation_costmap_layer SHARED
  src/elevation_layer.cpp
  src/elevation_height_layer.cpp
)

target_include_directories(elevation_costmap_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(elevation_costmap_layer ${dependencies})

pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

# costmap 용 LiDAR 거리 보정 (scan_range_bias.hpp)
add_executable(scan_range_bias src/scan_range_bias_node.cpp)
target_include_directories(scan_range_bias PRIVATE include)
ament_target_dependencies(scan_range_bias rclcpp sensor_msgs)
install(TARGETS scan_range_bias DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rover_pose test/test_rover_pose.cpp)
  target_link_libraries(test_rover_pose elevation_costmap_layer)
  ament_add_gtest(test_fov_truncation test/test_fov_truncation.cpp)
  target_link_libraries(test_fov_truncation elevation_costmap_layer)
  ament_add_gtest(test_sensor_range test/test_sensor_range.cpp)
  target_link_libraries(test_sensor_range elevation_costmap_layer)
  ament_add_gtest(test_scan_range_bias test/test_scan_range_bias.cpp)
  target_include_directories(test_scan_range_bias PRIVATE include)
  ament_add_gtest(test_level_gate test/test_level_gate.cpp)
  target_link_libraries(test_level_gate elevation_costmap_layer)
endif()

install(TARGETS elevation_costmap_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
install(FILES costmap_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(elevation_costmap_layer)
ament_export_dependencies(${dependencies})

ament_package()
