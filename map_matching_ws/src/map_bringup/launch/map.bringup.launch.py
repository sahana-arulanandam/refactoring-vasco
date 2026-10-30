#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node


def generate_launch_description():

    use_legacy_localization = LaunchConfiguration("use_legacy_localization")
    use_mapviz = LaunchConfiguration("use_mapviz")

    pkg_dir = get_package_share_directory(
        'copernicus_localization'
    )

    localization_launch = os.path.join(
        pkg_dir,
        'launch',
        'copernicus_localization.launch.py'
    )

    mapviz_launch = os.path.join(
        pkg_dir,
        'launch',
        'mapviz_iisc.launch.py'
    )

    matching_node = Node(
        package="copernicus_localization",
        executable="map_matching_node.py",
        name="map_matching_node",
        output="screen",
        condition=UnlessCondition(use_legacy_localization),
        parameters=[
            {
                "datum_lat": 13.0526649,
                "datum_lon": 77.5402716,
                "osm_file": os.path.join(pkg_dir, "config", "artgarage.osm"),
                "sigma_pos": 12.0,
                "heading_weight": 0.60,
                "min_speed": 0.05,
                "candidates_k": 14,
                "publish_rate": 10.0,
                "self_transition": 0.95,
                "odometry_topic": "/a300_00063/platform/odom/filtered",
                "use_sim_time": False,
            }
        ],
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            "use_legacy_localization",
            default_value="false",
            description=(
                "Start the legacy Copernicus EKF and robot description. "
                "Keep false when using diff_bot with VASCO."
            ),
        ),
        DeclareLaunchArgument(
            "use_mapviz",
            default_value="false",
            description="Launch the legacy MapViz visualization stack.",
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                localization_launch
            ),
            condition=IfCondition(use_legacy_localization),
        ),

        matching_node,

        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        mapviz_launch
                    ),
                    condition=IfCondition(use_mapviz),
                )
            ],
            condition=IfCondition(use_mapviz),
        ),
    ])
