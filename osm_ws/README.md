```mermaid
flowchart TD

    A["Raw OSM"]
    B["Graph Builder"]
    C["graph.json"]
    D["Global Planner"]
    E["nav_msgs/Path"]
    F["vasco_msgs/Route"]
    G["/matched_pose"]
    H["/goal_pose"]

    A -->|Build RoadGraph| B
    B -->|Save| C
    C -->|Load RoadGraph| D
    G --> D
    H --> D
    D -->|Publish| E
    D -->|Publish| F
```
**External topic used: /matched_pose from map_matching_ws**
# List of packages

1. osm_graph: Responsible for generating graph.json and publishing graph data. 
2. osm_visualizer: Creates markers required for visualization of graph.json in RViz2. 
3. osm_planner: Runs A*, publishes path visualization and path message for Nav2. 
4. osm_bringup: Responsible for launching required runtime nodes using their respective configs. 
# Packages breakdown

## 1. osm_graph

Consists of two nodes and two python helper modules. Also houses the config file for the entire workspace in /osm_graph/config/osm.yaml. All nodes in this workspace use the same config file from osm_graph package. 
### Modules
1. roadgraph.py -
	- Reads the .osm file and converts the road network into a collection of short line segments in local XY (meter) coordinates.
	- Splits long road segments (maximum 25 m).
	- Builds spatial indexes (KDTrees) to quickly find the nearest road, project positions onto road segments, and identify connected neighboring segments for navigation and localization.
	- Computes and stores segment metadata.
	- Core geometry module used consistently throughout the pipeline.

2. graph_io.py
	- Imports `roadgraph.py`.
	- Converts a `RoadGraph` into a JSON representation (`graph.json`) and can recreate a `RoadGraph` using the stored metadata.
	- Provides helper functions for nearest-segment projection and graph statistics (road type counts, average segment length, average heading).
### Nodes
1. graph_builder.py
	- Creates the `RoadGraph` from the input `.osm` file.
	- Calls `write_legacy_graph()` to generate and save `graph.json`.
	- Logs useful statistics such as the number of nodes and edges, average road segment length, average heading, and road type distribution.

2. graph_viewer.py
	- Loads `graph.json`.
	- Publishes two RViz visualization markers:
	    - **Red points** (`/graph_nodes`) representing graph nodes (segment endpoints). 
	    - **Cyan lines** (`/graph_edges`) representing road segments.    
	- Republishes these markers periodically (every second) so they remain visible in RViz.
	- Intended for debugging and verifying that the generated road graph matches the original OSM map.
## 2. osm_visualizer
Consists of one node: semantic_viz.py:
- Reads an OpenStreetMap (`.osm`) file and converts its geographic features into ROS visualization markers using local XY coordinates.
- Extracts roads, buildings, land use, intersections, graph candidate nodes, amenities, entrances, and text labels, and publishes each as a separate RViz visualization topic.
- Continuously republishes these markers so the complete semantic map is displayed in RViz.
## 3. osm_planner
Consists of one node: planner.py: 
- Loads graph.json, uses `/matched_pose` for initial pose, and listens to `/goal_pose`. 
- Projects both the start (`/matched_pose`) and the goal (`/goal_pose`) onto their nearest road segments before planning.
- A* search is performed over connected road segments in the `RoadGraph`, not over raw OSM nodes or graph.json nodes.
- After planning a route, checks each incoming `/matched_pose` against the planned route. The planner finds the nearest OSM segment by projecting the pose; it does not rely on a separately published matched-segment ID for this check.
- Treats the pose as off-route if its nearest segment is not in the planned A* segment sequence, or if its projection onto that segment is farther than the configured maximum distance. Normal transitions between segments that are part of the planned route do not trigger replanning.
- Requires three off-route pose updates by default before replanning, and enforces a three-second cooldown between off-route replans. These defaults are controlled by `off_route_confirmations` (3), `off_route_projection_max_m` (8.0 m), and `off_route_replan_cooldown_s` (3.0 s).
- When triggered, reruns A* from the latest matched pose's nearest road segment to the original projected goal segment. It retains the original destination; the goal is not moved to the robot's current position.
- Publishes:
	 -  `/graph_path` (`nav_msgs/Path`) for path visualization.
	- `/route` (`vasco_msgs/Route`), containing the projected start/goal poses and the sequence of road segment IDs forming the route.
	- Visualization markers for the projected start, projected goal, and planned path.
## 4. osm_bringup
Does not contain any nodes. Has one launch file: bringup.launch.py. 
- Launches semantic_viz.py and graph_viewer.py with the common config file. The launch file also defines a planner action, but it is not included in the returned launch description.
- Also launches RViz2 with the correct .rviz configuration. 
- Maintains a 3 second gap before running consecutive nodes. 
*Note: Run `planner.py` separately using the command below.*
# How to use

Update the filepaths in /root/osm_ws/src/osm_graph/config/osm.yaml.

```
cd osm_ws
colcon build

# Map matcher
ros2 launch map_bringup map.bringup.launch.py

# rosbag
ros2 bag play map_data6/ --clock

# OSM graph and visualizer
ros2 launch osm_bringup bringup.launch.py

# OSM planner - update yaml path according to your system 
ros2 run osm_planner planner --ros-args --params-file /root/osm_ws/src/osm_graph/config/osm.yaml
(Replace path to /osm.yaml as per your system). 

```
If a new .osm file is to be used, complete the following, then continue with above steps: 
1. Place the new .osm file at `osm_ws/src/osm_visualizer/maps/`
2. Update `osm_ws/src/osm_graph/config`
```
cd osm_ws 
colcon build
ros2 run osm_graph graph_builder \
  --ros-args \
  --params-file /root/osm_ws/src/osm_graph/config/osm.yaml
colcon build
source install/setup.bash
```

> [!important]
> 1. If map matcher workspace is unavailable, a simple placeholder script that publishes a synthetic `/matched_pose` is available in the workspace root. Run it using python3. 
> 2. planner.py requires navigator_ws to be installed and sourced in your environment. Ensure that navigator_ws is sourced **BEFORE** osm_ws.

