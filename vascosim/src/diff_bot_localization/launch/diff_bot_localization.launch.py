#!/usr/bin/env python3

from os.path import join
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():

    # Set the path to different files and folders.
    localization_pkg = get_package_share_directory("diff_bot_localization")
    ekf_params_path = join(localization_pkg, 'config', 'diff_bot_dual_ekf_navsat.yaml')
    rviz_config_file_path = join(localization_pkg, 'rviz', 'ekf_lio.rviz')

    use_sim_time = LaunchConfiguration("use_sim_time",)
    use_local_ekf = LaunchConfiguration("use_local_ekf",)
    use_global_ekf = LaunchConfiguration("use_global_ekf")
    use_datum = LaunchConfiguration("use_datum")
    use_rviz = LaunchConfiguration("use_localization_rviz")

    
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use Simulation Time"
    )

    declare_local_ekf = DeclareLaunchArgument(
        "use_local_ekf",
        default_value="True",
        description="Enable local EKF"
    )

    declare_global_ekf = DeclareLaunchArgument(
        "use_global_ekf",
        default_value="False",
        description="Enable global EKF"
    )

    declare_use_datum = DeclareLaunchArgument(
        'use_datum',
        default_value='True',
        description='Enable "wait_for_datum" parameter for navsat transform node'
    )

    declare_localization_rviz = DeclareLaunchArgument(
        "use_localization_rviz",
        default_value="False",
        description="Enable RViz"
    )
    

    local_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name="ekf_filter_node_odom",
        output='screen',
        parameters=[ekf_params_path, {"use_sim_time": use_sim_time}],
        remappings=[("odometry/filtered", "odometry/local")],
        condition=IfCondition(use_local_ekf)
    )

    global_ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name="ekf_filter_node_map",
        output='screen',
        parameters=[ekf_params_path, {"use_sim_time": use_sim_time}],
        remappings=[("odometry/filtered", "odometry/global")],
        condition=IfCondition(use_global_ekf)
    )
    
    navsat_transform = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name="navsat_transform",
        output='screen',
        parameters=[ekf_params_path,
                    {
                        "use_sim_time": use_sim_time,
                        "wait_for_datum": use_datum
                    }],
        remappings=[
            ("imu/data", "imu/data_raw"),
            ("gps/fix", "/gps"),
            ("gps/filtered", "gps/filtered"),
            ("odometry/gps", "odometry/gps"),
            ("odometry/filtered", "odometry/global"),
        ],
        condition=IfCondition(use_global_ekf)
    )

    start_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file_path],
        condition=IfCondition(use_rviz)
    )
       
    
    # Create the launch description and populate
    ld = LaunchDescription()

    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_local_ekf)
    ld.add_action(declare_global_ekf)
    ld.add_action(declare_use_datum)
    ld.add_action(declare_localization_rviz)
    
    # Add any actions
    ld.add_action(local_ekf)
    ld.add_action(global_ekf)
    ld.add_action(navsat_transform)
    ld.add_action(start_rviz)

    return ld
