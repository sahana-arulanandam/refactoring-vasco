cmake_minimum_required(VERSION 3.8)
project(lidar_terrain_segmentation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_geometry REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS filters)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

add_executable(lidar_ground_segmentation src/lidar_ground_segmentation.cpp)
ament_target_dependencies(lidar_ground_segmentation rclcpp sensor_msgs tf2_ros tf2_sensor_msgs)

add_executable(lidar_ground_segmentation_opt src/lidar_ground_segmentation_opt.cpp)
ament_target_dependencies(lidar_ground_segmentation_opt rclcpp sensor_msgs tf2_ros tf2_sensor_msgs)

add_executable(terrain_grid_builder src/terrain_grid_builder.cpp)
ament_target_dependencies(terrain_grid_builder rclcpp sensor_msgs nav_msgs)

add_executable(traversability_grid_builder src/traversability_grid_builder.cpp)
ament_target_dependencies(traversability_grid_builder rclcpp nav_msgs)

add_executable(pcd_to_occ src/pcd_to_occ.cpp)
ament_target_dependencies(pcd_to_occ rclcpp sensor_msgs nav_msgs)

add_executable(color_pointcloud src/color_pointcloud.cpp)
ament_target_dependencies(color_pointcloud rclcpp sensor_msgs pcl_ros pcl_conversions cv_bridge image_geometry tf2_ros tf2 tf2_sensor_msgs)

add_executable(pointcloud_to_laserscan src/pointcloud_to_laserscan.cpp)
ament_target_dependencies(pointcloud_to_laserscan rclcpp sensor_msgs)

install(TARGETS
  lidar_ground_segmentation
  lidar_ground_segmentation_opt
  terrain_grid_builder
  traversability_grid_builder
  pcd_to_occ
  color_pointcloud
  pointcloud_to_laserscan
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}/
)

ament_package()
