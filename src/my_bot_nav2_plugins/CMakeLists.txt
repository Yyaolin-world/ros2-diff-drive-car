cmake_minimum_required(VERSION 3.8)
project(my_bot_nav2_plugins)

find_package(ament_cmake REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(keepout_layer SHARED src/keepout_layer.cpp)
target_include_directories(keepout_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(keepout_layer rclcpp nav2_costmap_2d pluginlib)

pluginlib_export_plugin_description_file(nav2_costmap_2d keepout_layer.xml)

install(TARGETS keepout_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(keepout_layer)
ament_export_dependencies(rclcpp nav2_costmap_2d pluginlib)
ament_package()