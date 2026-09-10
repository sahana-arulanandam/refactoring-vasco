#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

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

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                localization_launch
            )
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
