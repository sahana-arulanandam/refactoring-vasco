note to self - recheck plugin. its just going around costmaps??

# refactoring-vasco

sourcing: 
1. source /opt/ros/humble/setup.bash
2. source /root/refactor_vasco/semantic-segmentation-demo/install/setup.bash
3. source /root/refactor_vasco/osm_ws/install/setup.bash
4. source /root/refactor_vasco/navigator_ws/install/setup.bash

launch commands: 
1. ros2 launch osm_bringup bringup.launch.py
2. ros2 launch map_bringup map.bringup.launch.py
3. ros2 launch diff_bot diff_bot_gazebo.launch.py
4. ros2 launch vasco vasco_navigation.launch.py use_sim_time:=True
5. ros2 run osm_planner planner --ros-args --params-file /root/osm_ws/src/osm_graph/config/osm.yaml

The refactored VASCO pipeline uses the diff_bot simulator's localization and
robot_state_publisher. Do not launch `copernicus_localization.launch.py` or
pass `use_legacy_localization:=true` to `map_bringup` at the same time; that
legacy stack publishes a second `map -> odom`/`odom -> base_footprint` TF tree
and a different robot description.

`map_bringup` starts the standalone OSM map matcher by default, which publishes
`/matched_pose` from `/odometry/global`. MapViz remains opt-in with
`use_mapviz:=true` and is not required for route publication.

after full launch, check:
1. ros2 topic list | grep -E 'segmentation|graph_path|route|goal_pose'
2. ros2 topic echo /segmentation/label_info
3. ros2 topic echo /segmentation/mask

Separate repo for vasco pipeline while refactoring to use new semantic seg methods. Integrate as new branch within existing repos once this is confirmed. 

current status - osm was being used as a suggestion. which was ok when turns were nearby. rewriting plugin.
