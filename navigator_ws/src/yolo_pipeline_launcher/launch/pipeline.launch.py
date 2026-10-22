from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node, SetParameter
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    yolo_model = LaunchConfiguration("yolo_model")
    yolo_costmap_width = LaunchConfiguration("yolo_costmap_width")
    yolo_costmap_height = LaunchConfiguration("yolo_costmap_height")
    yolo_costmap_resolution = LaunchConfiguration("yolo_costmap_resolution")
    yolo_costmap_publish_frequency = LaunchConfiguration(
        "yolo_costmap_publish_frequency"
    )

    # ---------------------------------------------------------
    # YOLO launch
    # ---------------------------------------------------------
    yolo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("yolo_bringup"),
                "launch",
                "yolo.launch.py",
            )
        ),
        launch_arguments={
            "model": yolo_model,
            "input_image_topic": "/depth_camera/image_raw",
            "use_tracking": "False",
            "use_debug": "True",
        }.items(),
    )

    # ---------------------------------------------------------
    # Road costmap
    # ---------------------------------------------------------
    road_costmap = Node(
        package="yolo_project",
        executable="road_costmap",
        output="screen",
        parameters=[
            {"use_sim_time": True},
        ],
    )

    # ---------------------------------------------------------
    # LiDAR costmap
    # ---------------------------------------------------------
    lidar_costmap = Node(
        package="lidar_costmap",
        executable="lidar_costmap",
        output="screen",
        parameters=[
            {"use_sim_time": True},
        ],
    )

    # ---------------------------------------------------------
    # Costmap fusion
    # ---------------------------------------------------------
    costmap_fusion = Node(
        package="costmap_fusion",
        executable="costmap_fusion",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "output_topic": "/yolo_costmap",
                "visual_topic": "/yolo_costmap_visual",
                "global_frame": "map",
                "robot_base_frame": "base_link",
                "width": yolo_costmap_width,
                "height": yolo_costmap_height,
                "resolution": yolo_costmap_resolution,
                "publish_frequency": yolo_costmap_publish_frequency,
            }
        ],
    )

    return LaunchDescription([
        # -----------------------------------------------------
        # Launch arguments
        # -----------------------------------------------------
        DeclareLaunchArgument(
            "yolo_model",
            default_value=os.path.join(
                "/root",
                "refactor_vasco",
                "navigator_ws",
                "best.pt",
            ),
        ),
        DeclareLaunchArgument(
            "yolo_costmap_width",
            default_value="200",
        ),
        DeclareLaunchArgument(
            "yolo_costmap_height",
            default_value="200",
        ),
        DeclareLaunchArgument(
            "yolo_costmap_resolution",
            default_value="0.05",
        ),
        DeclareLaunchArgument(
            "yolo_costmap_publish_frequency",
            default_value="5.0",
        ),

        # -----------------------------------------------------
        # Simulated time for nodes launched in this scope,
        # including nodes from the included YOLO launch.
        # -----------------------------------------------------
        GroupAction(
            scoped=True,
            actions=[
                SetParameter(
                    name="use_sim_time",
                    value=True,
                ),

                yolo_launch,
                road_costmap,
                lidar_costmap,
                costmap_fusion,
            ],
        ),
    ])
