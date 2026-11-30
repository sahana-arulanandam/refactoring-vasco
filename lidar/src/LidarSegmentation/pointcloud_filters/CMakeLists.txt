cmake_minimum_required(VERSION 3.8)
project(pointcloud_filters)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS filters)

include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

install(DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}/
)


add_executable(pcl_cropbox_filter src/pcl_cropbox_filter.cpp)
ament_target_dependencies(pcl_cropbox_filter rclcpp sensor_msgs tf2_ros tf2_sensor_msgs pcl_ros pcl_conversions)

add_executable(pcl_passthrough_filter src/pcl_passthrough_filter.cpp)
ament_target_dependencies(pcl_passthrough_filter rclcpp sensor_msgs pcl_ros pcl_conversions)

add_executable(pcl_angle_filter src/pcl_angle_filter.cpp)
ament_target_dependencies(pcl_angle_filter rclcpp sensor_msgs pcl_conversions)

add_executable(pointcloud_to_laserscan_node src/pointcloud_to_laserscan_node.cpp)
ament_target_dependencies(pointcloud_to_laserscan_node rclcpp sensor_msgs)

add_executable(pcd_ground_remove src/pcd_ground_remove.cpp)
ament_target_dependencies(pcd_ground_remove rclcpp pcl_ros pcl_conversions)

add_executable(pointcloud_nan_filter src/pointcloud_nan_filter.cpp)
ament_target_dependencies(pointcloud_nan_filter rclcpp sensor_msgs)



install(TARGETS
  pcl_cropbox_filter
  pcl_passthrough_filter
  pcl_angle_filter
  pointcloud_to_laserscan_node
  pcd_ground_remove
  pointcloud_nan_filter
  DESTINATION lib/${PROJECT_NAME}
)


ament_package()
