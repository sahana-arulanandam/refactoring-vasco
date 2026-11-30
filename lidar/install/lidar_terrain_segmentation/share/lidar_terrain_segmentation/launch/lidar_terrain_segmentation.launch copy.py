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
    rviz_config_file_path = join(lidar_segmentation_pkg, 'config', 'lidar_segmentation.rviz')

    copernicus_description_pkg = get_package_share_directory('copernicus_localization')
    

    lidar_segmentation = Node(
        package='lidar_terrain_segmentation',
        executable='lidar_ground_segmentation',
        name="lidar_segmentation_node",
        output='screen',
        parameters=[lidar_segmentation_params, {"use_sim_time": True}],
    )

    lidar_segmentation_opt = Node(
        package='lidar_terrain_segmentation',
        executable='lidar_ground_segmentation_opt',
        name="lidar_segmentation_opt_node",
        output='screen',
        parameters=[lidar_segmentation_params, {"use_sim_time": True}],
    )

    terrain_grid_builder = Node(
        package='lidar_terrain_segmentation',
        executable='terrain_grid_builder',
        name="terrain_grid_builder_node",
        output='screen',
        parameters=[lidar_segmentation_params, {"use_sim_time": True}],
    )

    traversability_grid_builder = Node(
        package='lidar_terrain_segmentation',
        executable='traversability_grid_builder',
        name="traversability_grid_builder_node",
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

    pcd_to_occupancy = Node(
        package='lidar_terrain_segmentation',
        executable='pcd_to_occ',
        name="pcd_to_occ",
    )

    color_pointcloud_node = Node(
        package='lidar_terrain_segmentation',
        executable='color_pointcloud',
        name="color_pointcloud",
        output='screen',
        parameters=[lidar_segmentation_params],
    )

    pointcloud_to_laserscan = Node(
        package='lidar_terrain_segmentation',
        executable='pointcloud_to_laserscan',
        name="pointcloud_to_laserscan",
        output='screen',
    )

    start_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file_path]
    )

    copernicus_rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(copernicus_description_pkg, "launch", "copernicus_rsp.launch.py")),
    )
       
    
    ld = LaunchDescription()
    
    ld.add_action(lidar_segmentation)
    # ld.add_action(lidar_segmentation_opt)
    # ld.add_action(terrain_grid_builder)
    # ld.add_action(traversability_grid_builder)
    ld.add_action(pcl_cropbox_filter)
    # ld.add_action(pcd_to_occupancy)
    # ld.add_action(start_rviz)
    # ld.add_action(copernicus_rsp)
    # ld.add_action(color_pointcloud_node)
    # ld.add_action(pointcloud_to_laserscan)

    return ld
