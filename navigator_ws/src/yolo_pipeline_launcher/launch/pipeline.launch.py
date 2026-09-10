from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    yolo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("yolo_bringup"),
                "launch",
                "yolo.launch.py",
            )
        ),
        launch_arguments={
            "model": "/root/road_seg.pt",
            "device": "cpu",
            "input_image_topic": "/depth_camera/image_raw",
            "use_tracking": "False",
            "use_debug": "True",
        }.items(),
    )

    road_costmap = Node(
        package="yolo_project",
        executable="road_costmap",
        output="screen",
    )

    lidar_costmap = Node(
        package="lidar_costmap",
        executable="lidar_costmap",
        output="screen",
    )

    costmap_fusion = Node(
        package="costmap_fusion",
        executable="costmap_fusion",
        output="screen",
    )

    return LaunchDescription([
        yolo_launch,
        road_costmap,
        lidar_costmap,
        costmap_fusion,
    ])
    
    
    
    
