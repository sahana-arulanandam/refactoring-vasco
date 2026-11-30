# refactoring-vasco

sourcing: 
1. source /opt/ros/humble/setup.bash
2. source /root/refactoring-vasco/semantic-segmentation-demo/install/setup.bash
3. source /root/refactoring-vasco/osm_ws/install/setup.bash
4. source /root/refactoring-vasco/navigator_ws/install/setup.bash

launch commands: (inside docker) 
1. ros2 launch osm_bringup bringup.launch.py
2. ros2 launch map_bringup map.bringup.launch.py
3. ros2 launch diff_bot diff_bot_gazebo.launch.py
4. ros2 launch vasco vasco_navigation.launch.py use_sim_time:=False 2>&1 | tee nav.log
5. ros2 run osm_planner planner --ros-args --params-file /root/refactoring-vasco/osm_ws/src/osm_graph/config/osm.yaml
6. ros2 launch lidar_terrain_segmentation lidar_terrain_segmentation_husky.launch.py
7. ros2 launch yolo_pipeline_launcher pipeline.launch.py

On host: 
1. rviz2 -d ~/.rviz2/osm.rviz
2. rviz2 -d ~/.rviz2/osm_nav.rviz

to cancel an active goal : 
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{goal_info: {goal_id: {uuid: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}, stamp: {sec: 0, nanosec: 0}}}"

**IMPORTANT: 
- When rebuilding the lidar workspace on Husky, you must build in this order, with these commands, from the /lidar directory. 
```
env -u AMENT_PREFIX_PATH     -u CMAKE_PREFIX_PATH     -u COLCON_PREFIX_PATH     -u ROS_PACKAGE_PATH     -u LD_LIBRARY_PATH     -u PYTHONPATH     bash -c '
source /opt/ros/humble/local_setup.
colcon build --symlink-install \\
--packages-select image_geometry \\
--cmake-clean-cache \\
--cmake-args \\
-DOpenCV_DIR:PATH=/usr/lib/
aarch64-linux-gnu/cmake/
opencv4

env -u AMENT_PREFIX_PATH     -u CMAKE_PREFIX_PATH     -u COLCON_PREFIX_PATH     -u ROS_PACKAGE_PATH     -u LD_LIBRARY_PATH     -u PYTHONPATH     bash -c '
source /opt/ros/humble/local_setup.
source install/local_setup.bash
colcon build --symlink-install \\
--packages-select lidar_terrain_segmentation \\
--cmake-clean-cache \\
--cmake-args \\
-DOpenCV_DIR:PATH=/usr/lib/
aarch64-linux-gnu/cmake/
opencv4

'
env -u AMENT_PREFIX_PATH     -u CMAKE_PREFIX_PATH     -u COLCON_PREFIX_PATH     -u ROS_PACKAGE_PATH     -u LD_LIBRARY_PATH     -u PYTHONPATH     bash -c '
source /opt/ros/humble/local_setup.
source install/local_setup.bash
colcon build --symlink-install \\
--packages-select pointcloud_filters \\
--cmake-clean-cache \\
--cmake-args \\
-DOpenCV_DIR:PATH=/usr/lib/
aarch64-linux-gnu/cmake/
opencv4
'
```
 

