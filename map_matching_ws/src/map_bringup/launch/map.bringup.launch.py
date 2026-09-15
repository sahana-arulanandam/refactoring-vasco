#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition


def generate_launch_description():

    use_legacy_localization = LaunchConfiguration("use_legacy_localization")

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

    return LaunchDescription([

        DeclareLaunchArgument(
            "use_legacy_localization",
            default_value="false",
            description=(
                "Start the legacy Copernicus EKF and robot description. "
                "Keep false when using diff_bot with VASCO."
            ),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                localization_launch
            ),
            condition=IfCondition(use_legacy_localization),
        ),

        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        mapviz_launch
                    )
                )
            ]
        ),
    ])
