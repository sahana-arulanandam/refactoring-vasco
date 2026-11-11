#!/usr/bin/env python3

from os.path import join
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    lidar_segmentation_pkg = get_package_share_directory("lidar_terrain_segmentation")
    lidar_segmentation_params = join(lidar_segmentation_pkg, 'config', 'lidar_segmentation.yaml')    

    lidar_segmentation = Node(
        package='lidar_terrain_segmentation',
        executable='lidar_ground_segmentation',
        name="lidar_segmentation_node",
        output='screen',
        parameters=[lidar_segmentation_params, {"use_sim_time": True}],
    )

    pcl_cropbox_filter = Node(
        package='pointcloud_filters',
        executable='pcl_cropbox_filter',
        name="pcl_cropbox_filter_node",
        output='screen',
        parameters=[lidar_segmentation_params, {"use_sim_time": True}],
    )
       
    
    ld = LaunchDescription()
    
    ld.add_action(lidar_segmentation)
    ld.add_action(pcl_cropbox_filter)

    return ld
