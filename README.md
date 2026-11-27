# refactoring-vasco

launch commands: 
1. ros2 launch osm_bringup bringup.launch.py
2. ros2 launch map_bringup map.bringup.launch.py
3. ros2 launch diff_bot diff_bot_gazebo.launch.py
4. ros2 launch vasco vasco_navigation.launch.py use_sim_time:=True 2>&1 | tee nav.log
5. ros2 run osm_planner planner --ros-args --params-file /root/refactor_vasco/osm_ws/src/osm_graph/config/osm.yaml
6. ros2 launch lidar_terrain_segmentation lidar_terrain_segmentation_husky.launch.py 
7. ros2 launch yolo_pipeline_launcher pipeline.launch.py

to cancel an active goal : 
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{goal_info: {goal_id: {uuid: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}, stamp: {sec: 0, nanosec: 0}}}"

