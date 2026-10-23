This package is the same as vasco v1 (see main branch), but implemented as a nav2 plugin. 

How to run: 

1. ros2 bag play map_data6/ --clock
2. ros2 launch map_bringup map.bringup.launch.py
3. ros2 launch yolo_pipeline_launcher pipeline.launch.py
4. ros2 launch osm_bringup bringup.launch.py
5. ros2 launch vasco vasco_navigation.launch.py   osm_file:=/root/osm_ws/src/osm_visualizer/maps/iisc_campus.osm   use_sim_time:=false
6. ros2 run vasco goal_parser

Note to self : Many unused python nodes are leftover from the old vasco. Identify and remove those. 
