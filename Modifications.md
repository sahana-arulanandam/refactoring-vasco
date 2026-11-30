# Workspace modification guide

This guide covers common changes to the `/root/refactor_vasco` pipeline. Prefer
changing launch arguments or source configuration files over editing code
defaults. The seven standard commands are listed in the [root README](README.md).

## Before changing parameters

1. Identify which of the seven commands starts the node you want to affect.
   A parameter file has no runtime effect if its node or launch branch is not
   started.
2. Check how a launch file passes parameters. Some launches override values
   from YAML, and some values are hard-coded in launch files rather than
   loaded from YAML.
3. After a change, rebuild the affected package if needed, source the
   intended workspace overlay, and confirm the runtime value with
   `ros2 param get /node_name parameter_name`. Verify topic names and frames
   as well as numeric values. When multiple parameters have been changed, `ros2 param dump /node_name` can prove to be more effective. 
4. Change one related group at a time and keep a note of the previous values
   so you can compare behavior or revert the change.

## 1. Changing the YOLO model

The standard pipeline starts YOLO through command 7:

```bash
ros2 launch yolo_pipeline_launcher pipeline.launch.py
```

The model path is exposed as the `yolo_model` launch argument in
[pipeline.launch.py](navigator_ws/src/yolo_pipeline_launcher/launch/pipeline.launch.py).
Its current default is:

```text
/root/refactor_vasco/navigator_ws/best.pt
```

Override the model without editing the launch file:

```bash
ros2 launch yolo_pipeline_launcher pipeline.launch.py \
  yolo_model:=/absolute/path/to/your_model.pt
```

The launcher passes this as the `model` argument to
[yolo.launch.py](navigator_ws/src/yolo_ros/yolo_bringup/launch/yolo.launch.py).
That launch also declares settings such as `model_type`, `device`,
`threshold`, image size, and mask options. The pipeline launcher currently
exposes only the model path and fused-costmap dimensions/frequency; to expose
other YOLO settings as pipeline arguments, add launch arguments in
`pipeline.launch.py` and pass them through to `yolo.launch.py`.

The YOLO node runs in the `yolo` namespace, subscribes to
`/depth_camera/image_raw` in this pipeline, and publishes detections consumed
by the mask publisher. Check that the selected model supports segmentation
masks: the road-mask pipeline depends on mask output, not just bounding boxes.
Also check that the model file exists and that the selected inference device
is available.

## 2. Changing the datum latitude and longitude

The datum is the geographic reference used to convert GPS/OSM coordinates
into the local map plane. A mismatch between localization, route planning,
and the OSM map origin can offset the matched pose from the road graph.

The standard simulation has several active or potentially active references.
Update and keep them aligned when changing the simulation/map datum:

- [map_bringup.launch.py](map_matching_ws/src/map_bringup/launch/map.bringup.launch.py)
  passes `datum_lat` and `datum_lon` directly to the active map matcher in
  command 2. These launch values override the map matcher's source defaults.
- [map_matching_node.py](map_matching_ws/src/copernicus_localization/src/map_matching_node.py)
  declares fallback defaults. These are used when the node is run without
  overriding launch parameters.
- [osm.yaml](osm_ws/src/osm_graph/config/osm.yaml) provides `origin_lat` and
  `origin_lon` for the OSM graph/planner.
- [diff_bot_dual_ekf_navsat.yaml](vascosim/src/diff_bot_localization/config/diff_bot_dual_ekf_navsat.yaml)
  contains the configured `navsat_transform` datum for the simulation.
- [vasco_navigation.launch.py](navigator_ws/src/vasco/launch/vasco_navigation.launch.py)
  declares reference latitude/longitude launch arguments. In the current
  launch source, these are not passed to a started node; changing them alone
  does not update the active map matcher.

Other source files containing the current coordinate values are listed below.
Some are legacy, optional, or test/visualization code and do not affect the
seven-command pipeline unless those paths are enabled or run separately:

- [copernicus_localization.launch.py](map_matching_ws/src/copernicus_localization/launch/copernicus_localization.launch.py)
  — legacy localization launch, conditional on
  `use_legacy_localization:=true`.
- [mapviz_iisc.launch.py](map_matching_ws/src/copernicus_localization/launch/mapviz_iisc.launch.py)
  — MapViz origin, conditional on `use_mapviz:=true`.
- [copernicus_gps_localization.yaml](map_matching_ws/src/copernicus_localization/config/copernicus_gps_localization.yaml)
  — legacy GPS localization configuration.
- [osm_context.py](navigator_ws/src/vasco/vasco/osm_context.py) — source
  parameter defaults; the current `vasco_navigation.launch.py` does not
  start this node.
- [nav.py](navigator_ws/src/vasco/vasco/nav.py) — older utility with
  hard-coded reference coordinates; not started by the seven commands.
- [graph.json](osm_ws/src/osm_graph/config/graph.json) — generated graph
  metadata. Do not edit this by hand; regenerate it after changing graph
  source configuration.
- [empty.world](vascosim/src/diff_bot/worlds/empty.world) — an alternate
  Gazebo world, not the Baylands world used by the default simulation launch.
- [rotate_lat_lon.py](vascosim/src/diff_bot/baylands_osm/rotate_lat_lon.py),
  [OSM_Test3.py](vascosim/src/diff_bot/baylands_osm/OSM_Test3.py),
  [OSM_Test4.py](vascosim/src/diff_bot/baylands_osm/OSM_Test4.py), and
  [route_map_test5.html](vascosim/src/diff_bot/baylands_osm/route_map_test5.html)
  — map preparation or standalone test/visualization files, not runtime
  navigation configuration.

This list includes files containing either of the two text values. It does not
mean every listed file contains both values; some test and visualization files
use nearby coordinates with additional decimal digits.

## 3. Changing the OSM map

The pipeline currently has more than one OSM path. Ensure the planner,
localization/map matcher, and visualizer use maps that cover the same area
and coordinate reference; changing only one path can make their geometry
disagree.

Files containing the literal `baylands.osm` are:

- [osm.yaml](osm_ws/src/osm_graph/config/osm.yaml) — active source configuration
  for graph generation. `graph_builder` reads its `osm_file`, origin, and
  `graph_output`; the separately launched planner reads the generated graph
  named by `graph_file`.
- [graph.json](osm_ws/src/osm_graph/config/graph.json) — generated graph
  metadata that records the source path. Regenerate it; do not edit it by hand.
- [map.bringup.launch.py](map_matching_ws/src/map_bringup/launch/map.bringup.launch.py)
  — active map matcher launch points to
  `copernicus_localization/config/baylands.osm`.
- [copernicus_localization.launch.py](map_matching_ws/src/copernicus_localization/launch/copernicus_localization.launch.py)
  — legacy map matcher/localization launch points to the same config map.
- [nav.py](navigator_ws/src/vasco/vasco/nav.py) — older hard-coded path; this
  node is not started by the standard commands.
- [routing_test.py](vascosim/src/diff_bot/routing_test.py),
  [custom_osm_viewer.py](vascosim/src/diff_bot/baylands_osm/custom_osm_viewer.py),
  [OSM_Test3.py](vascosim/src/diff_bot/baylands_osm/OSM_Test3.py), and
  [OSM_Test4.py](vascosim/src/diff_bot/baylands_osm/OSM_Test4.py) — standalone
  tests/viewers, not standard runtime configuration.

The workspace also contains map files named `baylands_offset.osm`. The
`osm_file` argument declared by
[vasco_navigation.launch.py](navigator_ws/src/vasco/launch/vasco_navigation.launch.py)
defaults to the visualizer's `baylands_offset.osm`, but in the current launch
source that argument is not passed to a started node. Do not assume changing
that argument updates the active planner or map matcher.

Suggested map-change workflow:

1. Put the replacement map in the appropriate source map directory and point
   the active map/planner configuration at it. Verify the map's coordinate
   reference and its alignment with the datum described above.
2. Update the active map-matcher path in
   `map_matching_ws/src/map_bringup/launch/map.bringup.launch.py` if the new
   map is intended for localization. This launch currently uses
   `copernicus_localization/config/baylands.osm`.
3. Update `osm_ws/src/osm_graph/config/osm.yaml` for route planning, including
   its `osm_file`, graph output path, and origin coordinates as needed.
4. Regenerate the planner graph from the updated parameter file, for example:

   ```bash
   cd /root/refactor_vasco/osm_ws
   colcon build --packages-select osm_graph
   source install/setup.bash
   ros2 run osm_graph graph_builder --ros-args \
     --params-file /root/refactor_vasco/osm_ws/src/osm_graph/config/osm.yaml
   ```

   Confirm `graph_output` and `graph_file` refer to the same graph file. Then
   restart `osm_planner` so it loads the regenerated graph and verify the
   generated graph and route in RViz.
5. If you also use the semantic map viewer, configure it to display the same
   geographic area. The default `osm_bringup` viewer has its own map
   configuration.
6. Search source files for the previous map filename and confirm every
   remaining reference is intentional. Test localization and route planning
   separately before a full navigation run.

## 4. Other useful runtime parameters

### Navigation and planner

- The active Nav2 parameter file is
  [smoother_version.yaml](navigator_ws/src/vasco/configs/smoother_version.yaml),
  selected by default in `vasco_navigation.launch.py`. It contains controller,
  costmap, planner, and goal-checker settings.
- The OSM planner declares `off_route_projection_max_m`,
  `off_route_confirmations`, and `off_route_replan_cooldown_s` in
  [planner.py](osm_ws/src/osm_planner/osm_planner/planner.py). Their defaults
  control when an off-route pose triggers replanning. They can be overridden
  in the ROS parameter file supplied to `ros2 run osm_planner planner`.
- Do not change controller frequency, DWB workload, costmap update rates, or
  TF timeouts merely to hide timing warnings. Measure the effect and validate
  navigation behavior when tuning these settings.

### LiDAR filtering and segmentation

[lidar_segmentation.yaml](lidar/src/LidarSegmentation/lidar_terrain_segmentation/config/lidar_segmentation.yaml)
configures the active crop-box filter and ground segmenter. It includes the
input/output cloud topics, crop bounds, target frame, grid resolution, ground
threshold, and neighbor-height difference. Topic changes must remain
consistent across the crop filter, segmenter, and Nav2 obstacle layer.

### YOLO and costmaps

Command 7's launch arguments include `yolo_costmap_width`,
`yolo_costmap_height`, `yolo_costmap_resolution`, and
`yolo_costmap_publish_frequency`. The road projection and road-boundary
costmap nodes also have parameters declared in their source; if they need to
be overridden from the pipeline launch, add and pass through explicit
parameters rather than assuming arguments to the pipeline are forwarded
automatically.

### Simulation sensors and frames

Robot sensor enable flags, topic names, and frame names are set in the
`diff_bot` xacro files and Gazebo world plugins. If changing a sensor topic or
frame, update its consumers as well: for example, the YOLO pipeline expects
the depth-camera image/info topics, while the LiDAR crop-box configuration
expects `/velodyne_points`.

## Building and sourcing after changes

Build only the workspace/package affected by the change, then source the
resulting overlay in the terminal used to launch it. For example:

```bash
cd /root/refactor_vasco/osm_ws
colcon build --packages-select osm_graph osm_planner
source install/setup.bash
```

When modifying package source or configuration, rebuild before testing; a
running ROS process does not automatically reload source YAML or launch-file
changes. Never rely on stale files under `install/` to verify that source
changes have taken effect.
