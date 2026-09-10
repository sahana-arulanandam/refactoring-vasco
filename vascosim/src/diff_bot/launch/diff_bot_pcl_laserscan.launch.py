#!/usr/bin/env python3

from os.path import join
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression, Command


def generate_launch_description():


    # Launch the spawn_entity node to spawn the robot in Gazebo
    start_pcl_to_laserscan_node = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        output='screen',
        parameters=[{
                'target_frame': 'velodyne',
                'transform_tolerance': 0.01,
                'min_height': 0.0,
                'max_height': 1.0,
                'angle_min': -1.5708,  # -M_PI/2
                'angle_max': 1.5708,  # M_PI/2
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.3333,
                'range_min': 0.2,
                'range_max': 10.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
        remappings=[
            ('/cloud_in', 'velodyne_points'),
        ]
    )
    
    

    # Create the launch description and populate
    ld = LaunchDescription()


    # Add any actions
    ld.add_action(start_pcl_to_laserscan_node)
    

    return ld
