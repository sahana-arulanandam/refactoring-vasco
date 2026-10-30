# refactoring-vasco

sourcing: 
1. source /opt/ros/humble/setup.bash
2. source /root/refactoring-vasco/semantic-segmentation-demo/install/setup.bash
3. source /root/refactoring-vasco/osm_ws/install/setup.bash
4. source /root/refactoring-vasco/navigator_ws/install/setup.bash

launch commands: 
1. ros2 launch osm_bringup bringup.launch.py
2. ros2 launch map_bringup map.bringup.launch.py
3. ros2 launch diff_bot diff_bot_gazebo.launch.py
4. ros2 launch vasco vasco_navigation.launch.py use_sim_time:=False 2>&1 | tee nav.log
5. ros2 run osm_planner planner --ros-args --params-file /root/refactoring-vasco/osm_ws/src/osm_graph/config/osm.yaml

to cancel an active goal : 
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{goal_info: {goal_id: {uuid: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}, stamp: {sec: 0, nanosec: 0}}}"

The refactored VASCO pipeline uses the diff_bot simulator's localization and
robot_state_publisher. Do not launch `copernicus_localization.launch.py` or
pass `use_legacy_localization:=true` to `map_bringup` at the same time; that
legacy stack publishes a second `map -> odom`/`odom -> base_footprint` TF tree
and a different robot description.

`map_bringup` starts the standalone OSM map matcher by default, which publishes
`/matched_pose` from `/odometry/global`. MapViz remains opt-in with
`use_mapviz:=true` and is not required for route publication.

Separate repo for vasco pipeline while refactoring to use new semantic seg methods. Integrate as new branch within existing repos once this is confirmed. 

