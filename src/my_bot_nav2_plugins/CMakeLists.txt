cmake_minimum_required(VERSION 3.8)
project(my_bot_nav2_plugins)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(keepout_layer SHARED src/keepout_layer.cpp)
target_include_directories(keepout_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(keepout_layer
  geometry_msgs
  nav2_costmap_2d
  pluginlib
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros)

pluginlib_export_plugin_description_file(nav2_costmap_2d keepout_layer.xml)

install(TARGETS keepout_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(keepout_layer)
ament_export_dependencies(
  geometry_msgs
  nav2_costmap_2d
  pluginlib
  rclcpp
  tf2
  tf2_geometry_msgs
  tf2_ros)
ament_package()
