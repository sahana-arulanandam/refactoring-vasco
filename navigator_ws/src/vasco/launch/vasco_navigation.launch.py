#!/usr/bin/env python3

import os
CUDA12_LIBS = (
    "/usr/local/lib/python3.10/dist-packages/nvidia/cublas/lib:"
    "/usr/local/lib/python3.10/dist-packages/nvidia/cuda_runtime/lib:"
    "/usr/local/lib/python3.10/dist-packages/nvidia/curand/lib:"
    "/usr/local/lib/python3.10/dist-packages/nvidia/cufft/lib:"
    "/usr/local/lib/python3.10/dist-packages/nvidia/cudnn/lib:"
    "/usr/local/lib/python3.10/dist-packages/nvidia/nvjitlink/lib"
)

SEGMENTATION_ENV = {
    "LD_LIBRARY_PATH": CUDA12_LIBS + ":" + os.environ.get("LD_LIBRARY_PATH", "")
}
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    nav2_params_file = LaunchConfiguration("nav2_params_file")
    osm_file = LaunchConfiguration("osm_file")
    reference_latitude = LaunchConfiguration("reference_latitude")
    reference_longitude = LaunchConfiguration("reference_longitude")
    road_centerline_params_file = LaunchConfiguration("road_centerline_params_file")
    osm_context_params_file = LaunchConfiguration("osm_context_params_file")

    vasco_share = get_package_share_directory("vasco")
    nav2_launch = os.path.join(
        vasco_share,
        "launch",
        "vasco_nav2_core.launch.py",
    )
    visualizer = get_package_share_directory("osm_visualizer")

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=os.path.join(
                    vasco_share,
                    "configs",
                    "smoother_version.yaml",
                ),
            ),
            DeclareLaunchArgument(
                "osm_file",
                default_value=os.path.join(visualizer, "maps", "baylands.osm"),
            ),
            DeclareLaunchArgument("reference_latitude", default_value="13.0267685"),
            DeclareLaunchArgument("reference_longitude", default_value="77.5627031"),
            DeclareLaunchArgument(
                "osm_context_params_file",
                default_value=os.path.join(vasco_share, "configs", "osm_context.yaml"),
            ),
            DeclareLaunchArgument(
                "road_centerline_params_file",
                default_value=os.path.join(
                    vasco_share, "configs", "road_association.yaml"
                ),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "params_file": nav2_params_file,
                    "autostart": "true",
                }.items(),
            ),
            Node(
                package="vasco",
                executable="osm_context",
                name="osm_context",
                output="screen",
                parameters=[
                    osm_context_params_file,
                    {
                        "osm_file": osm_file,
                        "reference_latitude": reference_latitude,
                        "reference_longitude": reference_longitude,
                        "use_sim_time": use_sim_time,
                    },
                ],
            ),
            #Node(
            #    package="vasco",
            #    executable="road_centerline",
            #    name="road_centerline",
            #    output="screen",
            #    parameters=[
            #        road_centerline_params_file,
            #        {
            #            "osm_file": osm_file,
            #            "reference_latitude": reference_latitude,
            #            "reference_longitude": reference_longitude,
            #            "use_sim_time": use_sim_time,
            #        },
            #    ],
            #),
            Node(
                package="semantic_segmentation_node",
                executable="segmentation_node",
                name="segmentation_node",
                output="screen",
                additional_env=SEGMENTATION_ENV,
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "input_topic": "/depth_camera/image_raw",
                        "mask_topic": "/segmentation/mask",
                        "confidence_topic": "/segmentation/confidence",
                        "label_info_topic": "/segmentation/label_info",
                        "overlay_topic": "/segmentation/overlay",
                        "publish_overlay": False,
                    }
                ],
            ),
            #Node(
            #    package="vasco",
            #    executable="goal_parser",
            #    name="goal_parser",
            #    output="screen",
            #),
        ]
    )
