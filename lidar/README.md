```mermaid
flowchart TD
    A["/velodyne_points<br/>simulated or robot LiDAR"]
    B["pcl_cropbox_filter_node"]
    C["/ouster/points_filtered"]
    D["lidar_segmentation_node"]
    E["/terrain/ground_points"]
    F["/terrain/non_ground_points"]
    G["VASCO costmap obstacle layer"]

    A --> B
    B --> C
    C --> D
    D --> E
    D --> F
    F --> G
```

# LiDAR workspace

## Purpose

The LiDAR workspace filters the simulated 3D point cloud and separates ground
from non-ground points. The active output feeds the navigation costmap's
obstacle layer. The workspace also contains optional terrain-grid and
point-cloud utility nodes, but the main pipeline command starts only the
crop-box filter and ground segmenter.

## Main pipeline command

From the seven commands in [`/root/refactor_vasco/README.md`](../README.md),
this workspace provides command **6**:

```bash
ros2 launch lidar_terrain_segmentation lidar_terrain_segmentation_husky.launch.py
```

The launch starts:

- `pcl_cropbox_filter_node` from `pointcloud_filters`
- `lidar_segmentation_node` from `lidar_terrain_segmentation`

Both use `lidar_terrain_segmentation/config/lidar_segmentation.yaml`.

## How it works

The crop-box filter receives the simulated Velodyne cloud, transforms it into
`base_link`, and crops the configured region. It publishes the filtered cloud
to `/ouster/points_filtered`. The ground segmenter consumes that filtered
cloud, groups points into cells, classifies ground using local height
thresholds, and publishes ground and non-ground clouds. VASCO's global
costmap obstacle layer consumes `/terrain/non_ground_points`.

The active launch does not start the alternative optimized segmenter,
terrain/traversability grid builders, point-cloud-to-laser-scan converter,
or the standalone filter launch files.

## Topics

| Node | Direction | Name | Type / purpose |
|---|---|---|---|
| `pcl_cropbox_filter_node` | Input | `/velodyne_points` | `sensor_msgs/PointCloud2`; simulated 3D LiDAR input |
| `pcl_cropbox_filter_node` | Output | `/ouster/points_filtered` | Cropped cloud; input to segmentation |
| `lidar_segmentation_node` | Input | `/ouster/points_filtered` | Filtered point cloud |
| `lidar_segmentation_node` | Output | `/terrain/ground_points` | Classified ground points |
| `lidar_segmentation_node` | Output | `/terrain/non_ground_points` | Obstacle points used by VASCO costmap |

The main data path is:

```text
/velodyne_points -> pcl_cropbox_filter_node
                 -> /ouster/points_filtered
                 -> lidar_segmentation_node
                 -> /terrain/ground_points
                 -> /terrain/non_ground_points
```

Both the input and target frames are determined by the YAML parameters; the
active filter and segmenter are configured to use `base_link`. The filter
does not replace the original `/velodyne_points` topic.

When using Husky, or any other robot/rosbag with a different lidar topic, it is sufficient to change the parameter input_pointcloud_topic under pcl_cropbox_filter_node at lidar_segmentation.yaml. 

## Other available nodes

`lidar_terrain_segmentation` also builds an optimized segmenter,
`terrain_grid_builder`, `traversability_grid_builder`, `pcd_to_occ`,
`color_pointcloud`, and `pointcloud_to_laserscan`. `pointcloud_filters`
contains passthrough/angle filters and other conversion/cleanup utilities.
Their launch files are not included by command 6.

## Build

The LiDAR packages are in `/root/refactor_vasco/lidar/src`. Build them with
ROS 2 Humble and their PCL/ROS dependencies available:

```bash
cd /root/refactor_vasco/lidar
colcon build
source install/setup.bash
```

**IMPORTANT: 
- When rebuilding this workspace on Husky, you must build in this order, with these commands, from the /lidar directory. 
```
env -u AMENT_PREFIX_PATH     -u CMAKE_PREFIX_PATH     -u COLCON_PREFIX_PATH     -u ROS_PACKAGE_PATH     -u LD_LIBRARY_PATH     -u PYTHONPATH     bash -c '
source /opt/ros/humble/local_setup.
colcon build --symlink-install \\
--packages-select image_geometry \\
--cmake-clean-cache \\
--cmake-args \\
-DOpenCV_DIR:PATH=/usr/lib/
aarch64-linux-gnu/cmake/
opencv4

env -u AMENT_PREFIX_PATH     -u CMAKE_PREFIX_PATH     -u COLCON_PREFIX_PATH     -u ROS_PACKAGE_PATH     -u LD_LIBRARY_PATH     -u PYTHONPATH     bash -c '
source /opt/ros/humble/local_setup.
source install/local_setup.bash
colcon build --symlink-install \\
--packages-select lidar_terrain_segmentation \\
--cmake-clean-cache \\
--cmake-args \\
-DOpenCV_DIR:PATH=/usr/lib/
aarch64-linux-gnu/cmake/
opencv4

'
env -u AMENT_PREFIX_PATH     -u CMAKE_PREFIX_PATH     -u COLCON_PREFIX_PATH     -u ROS_PACKAGE_PATH     -u LD_LIBRARY_PATH     -u PYTHONPATH     bash -c '
source /opt/ros/humble/local_setup.
source install/local_setup.bash
colcon build --symlink-install \\
--packages-select pointcloud_filters \\
--cmake-clean-cache \\
--cmake-args \\
-DOpenCV_DIR:PATH=/usr/lib/
aarch64-linux-gnu/cmake/
opencv4
'
```
