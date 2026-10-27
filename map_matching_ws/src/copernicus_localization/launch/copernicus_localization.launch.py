#!/usr/bin/env python3

from os.path import join
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    localization_pkg      = get_package_share_directory("copernicus_localization")
    ekf_params_path       = join(localization_pkg, 'config', 'copernicus_gps_localization.yaml')
    rviz_config_file_path = join(localization_pkg, 'config', 'ekf_lio.rviz')
    osm_file_path         = join(localization_pkg, 'config', 'baylands_offset.osm')

    local_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name="ekf_filter_node_odom",
        output='screen',
        parameters=[ekf_params_path, {"use_sim_time": True}],
        remappings=[("odometry/filtered", "odometry/local")],
    )

    global_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name="ekf_filter_node_map",
        output='screen',
        parameters=[ekf_params_path, {"use_sim_time": True}],
        remappings=[("odometry/filtered", "odometry/global")],
    )

    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name="navsat_transform",
        output='screen',
        parameters=[ekf_params_path, {"use_sim_time": True}],
        remappings=[
            ("imu/data",          "imu/data"),
            ("gps/fix",           "gps/fix"),
            ("gps/filtered",      "gps/filtered"),
            ("odometry/gps",      "odometry/gps"),
            ("odometry/filtered", "odometry/global"),
        ],
    )

    gps_republisher = Node(
        package='copernicus_localization',
        executable='gps_republisher',
        name="gps_republisher",
    )

    map_matching = Node(
        package='copernicus_localization',
        executable='map_matching_node.py',
        name='map_matching_node',
        output='screen',
        parameters=[{
            'datum_lat':       13.0267685,
            'datum_lon':       77.5627031,
            'osm_file':        osm_file_path,
            # sigma_pos=12m: GPS in this bag has ~12-15m constant offset.
            # sigma controls the Gaussian falloff; ~= expected GPS error.
            'sigma_pos':       12.0,   # tune ±3m to match your GPS offset
            # heading_weight=0.6: strong heading vote to reject parallel roads
            # and disambiguate at forks. Use 0.3-0.4 if heading is unreliable.
            'heading_weight':  0.60,
            'min_speed':       0.05,
            'candidates_k':    14,          # int, not float
            'publish_rate':    10.0,
            # ema_alpha=0.35: smooth output — kills the zigzag at junctions.
            # Lower = smoother but laggier. Higher = snappier but more jitter.
            'ema_alpha':       0.35,
            # self_transition=0.95: strong road persistence between steps.
            'self_transition': 0.95,
            'use_sim_time':    True,
        }],
    )

    start_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file_path]
    )

    copernicus_rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            join(localization_pkg, "launch", "copernicus_rsp.launch.py")),
    )

    ld = LaunchDescription()
    ld.add_action(local_ekf)
    ld.add_action(global_ekf)
    ld.add_action(navsat_transform)
    ld.add_action(copernicus_rsp)
    ld.add_action(gps_republisher)
    ld.add_action(map_matching)
    ld.add_action(start_rviz)

    return ld
