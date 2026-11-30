```mermaid
flowchart TD
    A["/odometry/global<br/>robot_localization"]
    B["TF: map to base_link<br/>heading when available"]
    C["OSM road map"]
    D["Map matcher<br/>HMM + road projection"]
    E["/matched_pose"]
    F["Matched segment ID,<br/>confidence, change"]
    G["OSM visualization<br/>and matched NavSatFix"]
    H["osm_planner + VASCO"]

    A --> D
    B --> D
    C --> D
    D --> E
    D --> F
    D --> G
    E --> H
```

*Please refer Map_Matching.pdf present at /map_matching_ws*
## Purpose

`map_matching_ws` converts global robot odometry into a pose snapped to the
road network in the configured OSM map. The active node uses an HMM over nearby
road segments and publishes `/matched_pose`, which is consumed by the OSM
planner and VASCO navigation.

## Main pipeline command

From the seven commands in [`/root/refactor_vasco/README.md`](../README.md),
this workspace provides command **2**:

```bash
ros2 launch map_bringup map.bringup.launch.py
```

By default, this starts `copernicus_localization/map_matching_node.py`.
`use_legacy_localization` and `use_mapviz` both default to `false`; therefore
the legacy localization stack and MapViz are not started by this command.
The map matcher expects odometry to be available from the simulation or
robot-localization pipeline, normally started separately.

## How it works

The map matcher loads the configured OSM file, converts road geometry into
local metric coordinates, and builds a spatial index and road adjacency graph.
It consumes `/odometry/global`, uses the robot heading from TF when available,
and applies HMM road selection, confidence handling, and position smoothing to
produce a road-aligned pose in the `map` frame. The launch file supplies the
default map path and reference latitude/longitude directly.

This launch file does **not** start the map matcher’s odometry producer. In the
simulation pipeline, `diff_bot_gazebo.launch.py` starts the robot localization
nodes that publish `/odometry/global`.

## Topics and transforms

| Direction | Name | Type / purpose |
|---|---|---|
| Input | `/odometry/global` | `nav_msgs/Odometry`; global-frame odometry used for map matching |
| Input via TF | `map` to `base_link` | Heading lookup; odometry orientation is used as fallback |
| Output | `/matched_pose` | `geometry_msgs/PoseStamped`; road-matched robot pose in `map` |
| Output | `/matched_segment_id` | `std_msgs/Int32`; selected OSM segment |
| Output | `/matched_segment_confidence` | `std_msgs/Float32`; match confidence |
| Output | `/matched_segment_changed` | `std_msgs/Bool`; whether the selected segment changed |
| Output | `/matched_navsat` | `sensor_msgs/NavSatFix`; matched pose converted to geographic coordinates |
| Output | `/osm_roads_viz` | `visualization_msgs/MarkerArray`; OSM road overlay |
| Output | `/robot_speed_viz` | `visualization_msgs/MarkerArray`; speed visualization |
| Output TF | `map` to `base_link_matched` | Matched position for visualization |

The principal downstream data connection is:

```text
/odometry/global -> map_matching_node -> /matched_pose
                                     -> /matched_segment_id
                                     -> /matched_segment_confidence
                                     -> /matched_segment_changed
```

The OSM planner consumes `/matched_pose` and `/goal_pose`. VASCO's planner
plugin and goal checker also use `/matched_pose`.

## Other launch files

- `copernicus_localization.launch.py` is the legacy EKF, NavSat, map-matching,
  RViz, GPS republisher, and robot-description composition. It is included
  only when `use_legacy_localization:=true`.
- `mapviz_iisc.launch.py` is included only when `use_mapviz:=true`.
- `copernicus_localization_lio.launch.py`, `copernicus_rsp.launch.py`, and
  `copernicus_description/launch/description.launch.py` are not started by
  the default pipeline command.

## Configuration and build

The active map matcher gets its principal settings from
`map_bringup/launch/map.bringup.launch.py`. The package also contains OSM and
localization configuration under `copernicus_localization/config`.

Build the package from the repository root with the ROS 2 Humble environment
sourced:

```bash
cd /root/refactor_vasco/map_matching_ws
colcon build
source install/setup.bash
```
