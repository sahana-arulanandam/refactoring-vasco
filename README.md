# refactoring-vasco

source /opt/ros/humble/setup.bash
source /root/refactor_vasco/semantic-segmentation-demo/install/setup.bash
source /root/refactor_vasco/osm_ws/install/setup.bash
source /root/refactor_vasco/navigator_ws/install/setup.bash

ros2 launch osm_bringup bringup.launch.py
ros2 launch map_bringup map.bringup.launch.py
ros2 launch diff_bot diff_bot_gazebo.launch.py
ros2 launch vasco vasco_navigation.launch.py use_sim_time:=True
ros2 run osm_planner planner --ros-args --params-file /root/osm_ws/src/osm_graph/config/osm.yaml

after full launch, check:
ros2 topic list | grep -E 'segmentation|graph_path|route|goal_pose'
ros2 topic echo /segmentation/label_info
ros2 topic echo /segmentation/mask

Separate repo for vasco pipeline while refactoring to use new semantic seg methods. Integrate as new branch within existing repos once this is confirmed. 

Status #1: first trial pending
