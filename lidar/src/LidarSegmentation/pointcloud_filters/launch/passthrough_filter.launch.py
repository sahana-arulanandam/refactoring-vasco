#!/usr/bin/env python3

from os.path import join
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument


def generate_launch_description():

    filters_pkg = get_package_share_directory('pointcloud_filters')
    filters_config_file = join(filters_pkg, "config/filter.yaml")

    params_file = LaunchConfiguration('params_file')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=filters_config_file,
        description='Full path to the ROS2 parameters file to use')

    start_passthrough_filter = Node(
        package='pointcloud_filters',
        executable='pcl_passthrough_filter',
        name='pcl_passthrough_filter_node',
        parameters=[params_file],
    )

    ld = LaunchDescription()

    ld.add_action(declare_params_file_cmd)

    ld.add_action(start_passthrough_filter)

    return ld