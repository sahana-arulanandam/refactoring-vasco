```mermaid
flowchart TD
    A["Gazebo world + diff_bot"]
    B["Wheel odometry"]
    C["IMU + GPS"]
    D["Local/global EKF<br/>+ navsat_transform"]
    E["/odometry/local"]
    F["/odometry/global"]
    G["Map matcher"]
    H["/matched_pose"]
    I["LiDAR + depth camera"]
    J["LiDAR and YOLO workspaces"]
    K["Nav2 controller"]
    L["/cmd_vel"]

    A --> B
    A --> C
    B --> D
    C --> D
    D --> E
    D --> F
    F --> G
    G --> H
    A --> I
    I --> J
    J --> K
    E --> K
    H --> K
    K --> L
    L --> A
```

# VASCO simulation workspace

## Purpose

`vascosim` provides the Gazebo simulation assets for the differential-drive
robot: the robot description, sensors, Baylands world, spawn launch, and
simulated odometry/localization. It supplies sensor data and velocity-command
interfaces used by the map matcher, LiDAR processing, YOLO pipeline, and
Nav2.

## Main pipeline command

From the seven commands in [`/root/refactor_vasco/README.md`](../README.md),
this workspace provides command **3**:

```bash
ros2 launch diff_bot diff_bot_gazebo.launch.py
```

The launch starts Gazebo with the default Baylands world, includes
`diff_bot_gazebo_spawn.launch.py` to publish the robot description and spawn
the robot, and includes `diff_bot_localization.launch.py`. With the defaults
passed by the parent launch, local EKF, global EKF, and localization RViz are
enabled. The spawn launch's own RViz action is commented out.

## How it works

The Gazebo world and `diff_bot.urdf.xacro` define the mobile robot and its
plugins. The differential-drive plugin subscribes to velocity commands and
publishes wheel odometry; the sensor plugins publish 2D/3D LiDAR, IMU, GPS,
and depth-camera data. `robot_state_publisher` combines the robot description
and joint states to publish the robot TF tree.

The local EKF fuses wheel odometry and IMU data to publish `/odometry/local`
and the `odom` transform. The NavSat transform supplies `/odometry/gps`; the
global EKF publishes `/odometry/global` for `map_matching_ws`. The map matcher
then publishes `/matched_pose`, which is used by the OSM planner and VASCO.

The intended major data flow is:

```text
Gazebo sensors -> odometry/localization -> /odometry/global
                                      -> map matcher -> /matched_pose
Gazebo 3D LiDAR -> LiDAR workspace -> /terrain/non_ground_points
Gazebo depth camera -> YOLO pipeline -> /road_mask/occupancy_grid
Nav2 controller -> /cmd_vel -> Gazebo differential-drive plugin
```

## Topics and transforms

### Robot and sensors

| Direction | Name | Type / purpose |
|---|---|---|
| Input | `/cmd_vel` | `geometry_msgs/Twist`; differential-drive command from Nav2 |
| Output | `/odometry/encoder` | `nav_msgs/Odometry`; wheel odometry from Gazebo |
| Output | `/ground_truth` | `nav_msgs/Odometry`; optional Gazebo ground truth |
| Output | `/scan` | `sensor_msgs/LaserScan`; 2D LiDAR |
| Output | `/velodyne_points` | `sensor_msgs/PointCloud2`; 3D LiDAR |
| Output | `/imu/data_raw` | `sensor_msgs/Imu`; simulated IMU |
| Output | `/gps` | `sensor_msgs/NavSatFix`; simulated GPS sensor |
| Output | `/depth_camera/image_raw` | `sensor_msgs/Image`; RGB stream used by YOLO |
| Output | `/depth_camera/camera_info` | `sensor_msgs/CameraInfo`; camera intrinsics used for mask projection |
| Output | `/depth_camera/depth/image_raw` | `sensor_msgs/Image`; depth stream |
| Output | `/depth_camera/points` | `sensor_msgs/PointCloud2`; camera point cloud |
| Output | `/joint_states` | Joint states from Gazebo, consumed by `robot_state_publisher` |

### Localization

| Direction | Name | Type / purpose |
|---|---|---|
| Input | `/odometry/encoder`, `/imu/data_raw` | Inputs to local/global `robot_localization` EKFs |
| Input | `/gps` | GPS input to `navsat_transform` |
| Output | `/odometry/local` | Locally filtered odometry consumed by Nav2 |
| Output | `/odometry/global` | Globally referenced odometry consumed by the map matcher |
| Output TF | `odom` to robot base | Local EKF transform; the URDF launch defaults to `publish_odom_tf:=false` for the Gazebo drive plugin |
| Output TF | `map` to `odom` | Global localization transform when the global EKF has the needed inputs |

`/tf` and `/tf_static` carry the robot and localization transforms.

## Notes

- `diff_bot_pcl_laserscan.launch.py` is an optional point-cloud-to-laser-scan
  launch and is not included by the main Gazebo launch.
- The default spawn enables the GPS sensor and the global EKF path. The
  `gps_republisher` C++ executable in the localization package subscribes to
  `gnss` and publishes `/gps/fix`; this differs from the simulator's `/gps`
  topic and is not the path used by the active `navsat_transform` remapping,
  which reads `/gps`.
- Sensor and localization availability depends on Gazebo, ROS plugins, TF,
  and the other pipeline workspaces being built and sourced.

## Build

Build from the `vascosim` workspace with ROS 2 Humble, Gazebo Classic, and
package dependencies available:

```bash
cd /root/refactor_vasco/vascosim
colcon build
source install/setup.bash
```
