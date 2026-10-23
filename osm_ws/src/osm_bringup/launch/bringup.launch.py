#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    launch_planner = LaunchConfiguration("launch_planner")

    # Config files
    osm_viz_config = os.path.join(
        get_package_share_directory('osm_graph'),
        'config',
        'osm.yaml'
    )

    graph_viewer_config = os.path.join(
        get_package_share_directory('osm_graph'),
        'config',
        'osm.yaml'
    )

    planner_config = os.path.join(
        get_package_share_directory('osm_graph'),
        'config',
        'osm.yaml'
    )

    rviz_config = os.path.join(
        get_package_share_directory('osm_visualizer'),
        'rviz2',
        'semantic_viz.rviz'
    )

    semantic_viz = Node(
        package='osm_visualizer',
        executable='semantic_viz',
        name='semantic_viz',
        output='screen',
        parameters=[osm_viz_config]
    )

    graph_viewer = Node(
        package='osm_graph',
        executable='graph_viewer',
        name='graph_viewer',
        output='screen',
        parameters=[graph_viewer_config]
    )

    planner = Node(
        package='osm_planner',
        executable='planner',
        name='planner',
        output='screen',
        parameters=[planner_config],
        condition=IfCondition(launch_planner),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "launch_planner",
            default_value="false",
            description="Launch the planner here instead of as a separate process",
        ),

        # t = 0s
        semantic_viz,

        # t = 3s
        TimerAction(
            period=3.0,
            actions=[graph_viewer]
        ),

        # t = 6s
        TimerAction(
            period=6.0,
            actions=[rviz]
        ),
    ])
