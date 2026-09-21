cmake_minimum_required(VERSION 3.8)
project(yolo_plugin)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)

add_library(yolo_costmap_layer SHARED
  src/yolo_costmap_layer.cpp
)

target_include_directories(yolo_costmap_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(yolo_costmap_layer
  rclcpp
  nav_msgs
  nav2_costmap_2d
  pluginlib
)

pluginlib_export_plugin_description_file(
  nav2_costmap_2d
  yolo_plugin.xml
)

install(
  TARGETS yolo_costmap_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES yolo_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
