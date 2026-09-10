cmake_minimum_required(VERSION 3.8)
project(copernicus_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# Install launch files, config files (including .osm), and rviz configs
install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}/
)

add_executable(gps_republisher src/gps_republisher.cpp)
ament_target_dependencies(gps_republisher rclcpp sensor_msgs)

install(TARGETS
  gps_republisher
  DESTINATION lib/${PROJECT_NAME}
)

# Python nodes
install(PROGRAMS
  src/map_matching_node.py
  src/waypoint_sender.py
  src/gps_repub.py
  src/gps_marker_pub.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
