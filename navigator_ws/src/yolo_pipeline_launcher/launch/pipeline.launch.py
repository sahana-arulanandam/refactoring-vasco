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
            "input_image_topic": "/zedx_front/zed_node/rgb/color/rect/image",
            "image_reliability": "2",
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
            {"use_sim_time": False},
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
            {"use_sim_time": False},
            {"input_topic": "/ouster/points"},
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
                "use_sim_time": False,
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
                "refactoring-vasco",
                "navigator_ws",
                "garage-seg.pt",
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
        # Use the robot's system clock for nodes in this scope.
        # -----------------------------------------------------
        GroupAction(
            scoped=True,
            actions=[
                SetParameter(
                    name="use_sim_time",
                    value=False,
                ),

                yolo_launch,
                road_costmap,
                lidar_costmap,
                costmap_fusion,
            ],
        ),
    ])
