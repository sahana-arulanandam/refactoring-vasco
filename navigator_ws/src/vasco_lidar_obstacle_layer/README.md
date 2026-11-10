# VASCO LiDAR obstacle costmap plugin (standalone package)

This is a separate ROS 2 / Nav2 costmap plugin package. It does **not** modify or replace `yolo_plugin`.

## What it does

- Subscribes to `/terrain/non_ground_points` (`sensor_msgs/msg/PointCloud2`).
- Subscribes to `/road_mask/occupancy_grid` (`nav_msgs/msg/OccupancyGrid`).
- Transforms LiDAR points into the global costmap frame at the cloud timestamp.
- Uses the camera road occupancy grid to restrict obstacle marking/inflation to camera-confirmed road cells.
- Marks obstacle seed cells lethal and applies a radial soft cost gradient capped at 89, below the current VASCO planner's hard threshold of 90.
- Intended to be enabled in the **global costmap only** for the first integration test. The local costmap is intentionally not changed.

`road_costmap.cpp` and the existing `yolo_plugin` package remain untouched.

## Install into the workspace

Extract this package directory into:

`~/refactor_vasco/navigator_ws/src/vasco_lidar_obstacle_layer`

If that directory already contains the earlier incomplete copy created from the previous bundle, back it up first, then replace it with this complete package directory. Do not overwrite `src/yolo_plugin`.

## Build

```bash
cd ~/refactor_vasco/navigator_ws
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to vasco_lidar_obstacle_layer --symlink-install
source install/setup.bash
```

## Configure Nav2

Use `config/lidar_obstacle_layer_plugin.yaml` as the exact plugin block. In the **global** costmap configuration:

1. Keep the existing `yolo_costmap_layer` entry.
2. Add `lidar_obstacle_layer` after it in the `plugins` array.
3. Add the parameter block from the supplied YAML fragment.
4. Set the plugin class to `vasco_lidar_obstacle_layer::LidarObstacleLayer`.

An updated copy of the supplied active config is included at `config/smoother_version_lidar.yaml`; its LiDAR class identifier has been updated for this standalone package. Check that your Nav2 launch actually loads that file before using it.

Do not add the plugin to the local costmap yet. First verify that the global costmap marks LiDAR obstacles and NavFn plans around them.

## Verification status

The package layout, CMake metadata, package manifest, and plugin XML are prepared. The YAML and XML can be statically parsed. A ROS/Nav2 C++ build has **not** been run in this environment; compile and runtime validation must happen in your workspace.
