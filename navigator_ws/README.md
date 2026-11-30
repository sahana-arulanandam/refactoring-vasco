```mermaid
flowchart TD
    A["/matched_pose<br/>map_matching_ws"]
    B["/goal_pose<br/>RViz / OSM planner"]
    C["osm_planner"]
    D["/route_segments"]
    E["YOLO road-mask pipeline"]
    F["LiDAR costmap pipeline"]
    G["Nav2 planner + controller<br/>VASCO plugins"]
    H["/cmd_vel"]
    I["Robot / simulator"]

    A --> C
    B --> C
    C --> D
    A --> G
    D --> G
    E --> G
    F --> G
    G --> H
    H --> I
```

# Navigator workspace

## Purpose

`navigator_ws` contains the VASCO/Nav2 navigation stack, its custom planner,
goal checker, behavior-tree plugins and costmap layers, as well as the YOLO
road-mask and LiDAR costmap pipeline. It consumes routes from `osm_planner`
and localization from `map_matching_ws`, then commands the robot through
`/cmd_vel`.

## Main pipeline commands

From the seven commands in [`/root/refactor_vasco/README.md`](../README.md),
this workspace provides:

**Command 4 — VASCO navigation**

```bash
ros2 launch vasco vasco_navigation.launch.py use_sim_time:=True 2>&1 | tee nav.log
```

This includes `vasco_nav2_core.launch.py`, which starts the Nav2 controller,
planner, smoother, behavior, BT navigator, and navigation lifecycle manager.
It also starts `osm_context` for OSM context visualization/topology output.
The launch file defines `road_centerline` and `goal_parser`, but those actions
are commented out. The OSM route planner is a separate process (command 5).

**Command 7 — YOLO and costmap pipeline**

```bash
ros2 launch yolo_pipeline_launcher pipeline.launch.py
```

This includes `yolo_bringup/yolo.launch.py` and starts YOLO inference,
debugging, mask conversion, LiDAR costmap generation, and costmap fusion.
The pipeline passes `use_tracking=False`; the 3D detection node remains off
because `use_3d` defaults to false.

## How navigation works

1. `map_matching_ws` publishes `/matched_pose` and matched-segment metadata.
2. The separately launched OSM planner (root README command 5) receives
   `/matched_pose` and RViz's `/goal_pose`, then publishes `/route_segments`
   and path/route visualization.
3. The configured `VascoV3Navfn` planner plugin consumes `/route_segments` and
   `/matched_pose` as OSM route guidance. Nav2 receives navigation requests
   through its `NavigateToPose` action (typically from RViz) and runs the
   controller/behavior tree. The custom goal checker also uses fresh
   `/matched_pose` data.
4. YOLO turns the depth-camera image into a road mask and occupancy grid.
   The road costmap and LiDAR obstacle costmap are fused and published on
   `/yolo_costmap`. Nav2's configured costmap layers subscribe separately to
   road occupancy/costmap data and segmented LiDAR obstacles.
5. The controller publishes velocity commands on `/cmd_vel`.

`RoadMaskFresh` in the active behavior tree monitors incoming
`/road_mask/occupancy_grid` messages for freshness during a goal. It does not
judge freshness from mask contents.

## Principal topics

### Navigation and route

| Direction | Name | Type / purpose |
|---|---|---|
| Input | `/matched_pose` | `geometry_msgs/PoseStamped`; matched pose used by the planner plugin and goal checker |
| Input | `/route_segments` | `vasco_msgs/RouteSegments`; ordered OSM route from `osm_planner` |
| Goal input | `/navigate_to_pose` | Nav2 `NavigateToPose` action; navigation request interface |
| External planner input | `/goal_pose` | `geometry_msgs/PoseStamped`; consumed by the separately launched `osm_planner` when setting a route |
| Input | `/odometry/local` | Local odometry used by Nav2 controller and BT navigator |
| Input | `/road_mask/occupancy_grid` | `nav_msgs/OccupancyGrid`; YOLO road segmentation, also watched by the BT and costmap layers |
| Input | `/road_mask/costmap` | Road-derived costs for the YOLO costmap layer and fusion |
| Input | `/terrain/non_ground_points` | Segmented obstacle cloud consumed by the global costmap obstacle layer |
| Output | `/cmd_vel` | `geometry_msgs/Twist`; velocity command to the robot |
| Output | `/vasco_route_status` | `vasco_msgs/VascoRouteStatus`; route progress/status from `VascoV3Navfn` |
| Output | `/osm_current_segment`, `/osm_expected_network`, `/osm_intersections`, `/osm_context_text` | OSM context visualization |
| Output | `/osm_local_network`, `/osm_segment_topology` | Structured OSM context/topology data |

Nav2 also uses its standard action, lifecycle, costmap, and TF interfaces.
Planner paths are returned through Nav2's planner action flow; they are not
listed here as a separate topic.

### YOLO and costmaps

| Direction | Name | Type / purpose |
|---|---|---|
| Input | `/depth_camera/image_raw` | RGB camera image for YOLO inference |
| Input | `/depth_camera/camera_info` | Camera intrinsics used to project the mask |
| Input | `/velodyne_points` | Simulated 3D LiDAR cloud for the independent LiDAR costmap |
| Output | `/yolo/detections` | `yolo_msgs/DetectionArray`; YOLO results |
| Output | `/yolo/mask_image` | Segmentation mask image made from detections |
| Output | `/road_mask/occupancy_grid` | `nav_msgs/OccupancyGrid`; mask projected into a local grid |
| Output | `/road_mask/costmap` | Road-boundary cost grid |
| Output | `/lidar_costmap`, `/lidar_costmap_inflated` | LiDAR occupancy and inflated obstacle grids |
| Output | `/yolo_costmap` | Fused road/LiDAR cost grid; the configured Nav2 layers subscribe to the separate road and segmented-LiDAR topics above |
| Output | `/yolo_costmap_visual`, `/road_mask/costmap_visual`, `/lidar_costmap_visual` | Debug/visualization images or grids |

The configured pipeline is:

```text
/depth_camera/image_raw -> /yolo/detections -> /yolo/mask_image
                         -> /road_mask/occupancy_grid -> /road_mask/costmap
/velodyne_points -> /lidar_costmap_inflated
/road_mask/costmap + /lidar_costmap_inflated -> /yolo_costmap
```

## Other launch and package entry points

- `vasco/launch/vasco_nav2_core.launch.py` starts the Nav2 servers and is
  included by `vasco_navigation.launch.py`.
- `yolo_bringup/launch/yolo.launch.py` is included by the pipeline launcher.
  The model-specific launch files (YOLOv5/8/9/10/11/12/26, YOLO-World, and
  YOLOE) are alternatives, not additional launches in command 7.
- `vasco_bt_plugins`, `goal_checker_vasco`, `vasco_v3_navfn`,
  `vasco_lidar_obstacle_layer`, and `yolo_plugin` provide plugins loaded by
  the active Nav2 configuration.

## Build

Build this workspace with its ROS 2 dependencies available and sourced:

```bash
cd /root/refactor_vasco/navigator_ws
colcon build
source install/setup.bash
```
