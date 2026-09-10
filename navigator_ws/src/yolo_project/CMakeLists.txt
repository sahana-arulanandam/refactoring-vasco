cmake_minimum_required(VERSION 3.8)
project(yolo_project)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(yolo_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(mask_unproject
  src/mask_unproject.cpp
)

target_include_directories(mask_unproject PRIVATE
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(mask_unproject
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  cv_bridge
  tf2_ros
  tf2_geometry_msgs
)

target_link_libraries(mask_unproject
  ${OpenCV_LIBS}
  Eigen3::Eigen
)

install(TARGETS mask_unproject
  DESTINATION lib/${PROJECT_NAME}
)



add_executable(mask_publisher
  src/mask_publisher.cpp
)
target_include_directories(mask_publisher PRIVATE
${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(mask_publisher
  rclcpp
  sensor_msgs
  yolo_msgs
  cv_bridge
)
target_link_libraries(mask_publisher
${OpenCV_LIBS}
)
install(TARGETS mask_publisher
  DESTINATION lib/${PROJECT_NAME}
)


add_executable(road_costmap
  src/road_costmap.cpp
)
target_include_directories(road_costmap PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)
ament_target_dependencies(road_costmap
  rclcpp
  nav_msgs
)
target_link_libraries(road_costmap
  ${OpenCV_LIBS}
)
install(TARGETS road_costmap
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()