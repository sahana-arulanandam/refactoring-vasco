# refactoring-vasco

```mermaid
flowchart TD
    SIM["vascosim<br/>Gazebo robot, odometry, sensors"]
    MAP["map_matching_ws<br/>OSM road matching"]
    OSM["osm_ws<br/>OSM visualization + route planner"]
    LIDAR["lidar<br/>Point-cloud filtering + segmentation"]
    NAV["navigator_ws<br/>VASCO / Nav2 + YOLO + costmaps"]
    GOAL["RViz goal<br/>/goal_pose"]
    CMD["/cmd_vel"]

    SIM -->|/odometry/global| MAP
    MAP -->|/matched_pose| OSM
    GOAL --> OSM
    OSM -->|/route_segments| NAV
    MAP -->|/matched_pose| NAV
    SIM -->|/velodyne_points| LIDAR
    LIDAR -->|/terrain/non_ground_points| NAV
    SIM -->|depth camera images| NAV
    NAV --> CMD
    CMD --> SIM
```

## Overview

### Motivation

This repository brings together the components needed to test map-aware
autonomous navigation in a controlled ROS 2 simulation. Rather than navigating
only toward a geometric goal, the robot is localized against an
OpenStreetMap (OSM) road network, receives a route through that network, and
uses perception-derived costmaps while following the route. Keeping these
parts in separate workspaces makes the simulator, localization, route planner,
navigation stack, and perception pipelines independently buildable.

### General pipeline

At a high level, the data flow is:

```text
Gazebo robot
  ├─ wheel odometry + IMU + GPS
  │    └─ localization EKFs -> /odometry/global
  │                              └─ map matching -> /matched_pose
  ├─ 3D LiDAR -> crop/filter -> ground segmentation
  │                              └─ /terrain/non_ground_points
  └─ depth camera -> YOLO detections -> road mask
                                     └─ /road_mask/occupancy_grid

OSM map + /matched_pose + RViz /goal_pose
  └─ osm_planner -> /route_segments
                     └─ VASCO/Nav2 planning and control -> /cmd_vel -> Gazebo

Road-mask and LiDAR data -> costmap layers / costmap fusion
                          └─ navigation obstacle and drivable-area context
```

In the standard flow, RViz from `osm_bringup` displays the semantic map and
provides a location to select a goal. `osm_planner` projects the current
matched pose and selected goal onto the road graph, plans over connected OSM
segments, and publishes the route. VASCO's Nav2 planner plugin uses that route
as OSM guidance; Nav2's controller then produces velocity commands for the
simulated robot.

The LiDAR and YOLO pipelines process sensor data independently. They provide
obstacle and road information to VASCO's costmap layers; the YOLO launcher
also publishes a fused costmap output for the perception pipeline. The
configured Nav2 layers subscribe to their configured road and LiDAR inputs.

### Result observed

With the required nodes running and the simulated robot localized, selecting
a goal on the OSM map gives the planner a start pose and destination. The
planner publishes a road-network route, and Nav2 attempts to follow it while
using the available perception and costmap data. In Gazebo, the expected
visible result is the differential-drive robot moving toward the selected
goal, with route and map visualizations available in RViz.

This describes the intended end-to-end behavior; actual navigation depends on
the map, TF tree, sensor data, localization, and all required ROS nodes being
available and correctly configured.

## Workspace breakdown

### `osm_ws`

**Purpose:** Loads and visualizes the OSM road network and plans a route over
the graph of connected road segments.

**Main commands:** Commands 1 and 5 below. `osm_bringup` starts the semantic
map visualization, graph viewer, and RViz. The bringup file defines a planner
action but does not add it to the launched actions, so `osm_planner` is
started separately by command 5.

**How it works:** `osm_planner` loads the configured graph, subscribes to
`/matched_pose` and `/goal_pose`, projects the start and goal onto nearby road
segments, and runs A* over the road graph. It publishes the path and route
data. If the matched pose moves off the planned segment sequence, the planner
requires multiple off-route observations and respects a cooldown before
replanning to the original destination.

**Principal topics:**

- Inputs: `/matched_pose` (`geometry_msgs/PoseStamped`), `/goal_pose`
  (`geometry_msgs/PoseStamped`).
- Outputs: `/graph_path` (`nav_msgs/Path`), `/route` (`vasco_msgs/Route`),
  `/route_segments` (`vasco_msgs/RouteSegments`), and path/start/goal
  visualization markers.
- `osm_bringup` also starts `semantic_viz` and `graph_viewer`, which publish
  map and graph visualization markers for RViz.

### `navigator_ws`

**Purpose:** Provides VASCO's Nav2 navigation stack, its custom OSM planner
plugin and goal checker, behavior-tree plugins, costmap plugins, and the
YOLO/LiDAR costmap processing pipeline.

**Main commands:** Commands 4 and 7 below. Command 4 launches VASCO and the
Nav2 servers; command 7 starts YOLO inference, road-mask processing, LiDAR
costmap generation, and costmap fusion.

**How it works:** Nav2 accepts a navigation goal through its
`NavigateToPose` action. Its configured planner plugin consumes
`/route_segments` and `/matched_pose` as OSM route guidance. The controller
uses local odometry and the configured costmaps to generate velocity
commands. The goal checker evaluates the fresh matched pose against the goal.
The behavior tree monitors road-mask message freshness for its
segmentation-specific recovery behavior.

The YOLO pipeline consumes the depth-camera image, converts detections into a
mask and occupancy grid, and produces a road costmap. Its LiDAR costmap node
independently converts the simulated point cloud to an obstacle grid. Fusion
publishes `/yolo_costmap`; Nav2's configured costmap layers use the road-mask
and segmented-LiDAR topics specified in the Nav2 parameters.

**Principal topics:**

- Inputs: `/matched_pose`, `/route_segments`, `/odometry/local`,
  `/road_mask/occupancy_grid`, `/road_mask/costmap`, and
  `/terrain/non_ground_points`.
- Perception inputs: `/depth_camera/image_raw`,
  `/depth_camera/camera_info`, and `/velodyne_points`.
- Outputs: `/cmd_vel`, `/vasco_route_status`, `/road_mask/occupancy_grid`,
  `/road_mask/costmap`, `/lidar_costmap_inflated`, and `/yolo_costmap`.
- RViz goals normally arrive on `/goal_pose` for `osm_planner`; navigation
  requests to Nav2 use its `NavigateToPose` action interface.

### `map_matching_ws`

**Purpose:** Estimates the robot's pose on the configured OSM road network
using global odometry, heading, and road-graph context.

**Main command:** Command 2 below, `map_bringup`. With its defaults, this
launches `map_matching_node.py`; legacy localization and MapViz launch
branches are disabled.

**How it works:** The map matcher loads OSM roads, builds a spatial index and
road adjacency data, then applies road matching and smoothing to incoming
global odometry. It publishes a road-aligned pose in the `map` frame and
matched-segment metadata. The OSM planner and VASCO consume `/matched_pose`.
In the simulation, `/odometry/global` is provided by the localization stack
started from `vascosim`.

**Principal topics:**

- Input: `/odometry/global` (`nav_msgs/Odometry`); heading lookup also uses
  TF from `map` to `base_link` when available.
- Outputs: `/matched_pose` (`geometry_msgs/PoseStamped`),
  `/matched_segment_id`, `/matched_segment_confidence`,
  `/matched_segment_changed`, `/matched_navsat`, `/osm_roads_viz`, and
  `/robot_speed_viz`.
- TF output: `map` to `base_link_matched` for matched-pose visualization.

### `vascosim`

**Purpose:** Provides the Gazebo Classic simulation, Baylands world,
differential-drive robot model, simulated sensors, and localization nodes.

**Main command:** Command 3 below, `diff_bot_gazebo.launch.py`.

**How it works:** Gazebo starts the world and spawns the robot from its xacro
description. Gazebo plugins provide wheel odometry, LiDAR, IMU, GPS, and depth
camera data. The included `diff_bot_localization.launch.py` starts the local
and global EKFs and the NavSat transform node using the parent launch's
defaults. The local EKF provides `/odometry/local` to Nav2; the global EKF
provides `/odometry/global` to map matching. Nav2's `/cmd_vel` commands drive
the simulated differential-drive plugin.

**Principal topics:**

- Input: `/cmd_vel` (`geometry_msgs/Twist`).
- Outputs: `/odometry/encoder`, `/odometry/local`, `/odometry/global`,
  `/scan`, `/velodyne_points`, `/imu/data_raw`, `/gps`,
  `/depth_camera/image_raw`, `/depth_camera/camera_info`,
  `/depth_camera/depth/image_raw`, and `/depth_camera/points`.
- TF: robot frames from `robot_state_publisher` and localization transforms
  including `odom` and `map`.

### `lidar`

**Purpose:** Filters the simulated 3D LiDAR point cloud and separates ground
from non-ground points so navigation can use non-ground returns as obstacles.

**Main command:** Command 6 below,
`lidar_terrain_segmentation_husky.launch.py`.

**How it works:** The active launch starts `pcl_cropbox_filter_node` followed
by `lidar_segmentation_node`. The crop-box filter transforms and crops
`/velodyne_points`, publishing `/ouster/points_filtered`. The segmentation
node classifies the filtered cloud into ground and non-ground points using
the configured cell and height thresholds. The global costmap obstacle layer
consumes `/terrain/non_ground_points`.

**Principal topics:**

- Input: `/velodyne_points` (`sensor_msgs/PointCloud2`).
- Intermediate output/input: `/ouster/points_filtered`
  (`sensor_msgs/PointCloud2`).
- Outputs: `/terrain/ground_points` and `/terrain/non_ground_points`
  (`sensor_msgs/PointCloud2`).

Other LiDAR utilities, such as terrain-grid builders and point-cloud filter
launch files, are available in the workspace but are not started by the
main pipeline command.

## Main launch commands

The following are the seven commands used to start the main pipeline. Start
each long-running command in its own terminal after sourcing the relevant
workspace setup files and dependencies.

1. **OSM map, graph viewer, and RViz**

   ```bash
   ros2 launch osm_bringup bringup.launch.py
   ```

2. **Map matching**

   ```bash
   ros2 launch map_bringup map.bringup.launch.py
   ```

3. **Gazebo robot simulation and localization**

   ```bash
   ros2 launch diff_bot diff_bot_gazebo.launch.py
   ```

4. **VASCO/Nav2 navigation**

   ```bash
   ros2 launch vasco vasco_navigation.launch.py use_sim_time:=True 2>&1 | tee nav.log
   ```

5. **OSM route planner**

   ```bash
   ros2 run osm_planner planner --ros-args --params-file /root/refactor_vasco/osm_ws/src/osm_graph/config/osm.yaml
   ```

6. **LiDAR crop and ground segmentation**

   ```bash
   ros2 launch lidar_terrain_segmentation lidar_terrain_segmentation_husky.launch.py
   ```

7. **YOLO road-mask and costmap pipeline**

   ```bash
   ros2 launch yolo_pipeline_launcher pipeline.launch.py
   ```

## Canceling a navigation goal

Cancel the active Nav2 goal with:

```bash
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal \
  "{goal_info: {goal_id: {uuid: [0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0]}, stamp: {sec: 0, nanosec: 0}}}"
```
