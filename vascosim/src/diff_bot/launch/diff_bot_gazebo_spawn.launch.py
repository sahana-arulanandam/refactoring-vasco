#!/usr/bin/env python3

from os.path import join
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression, Command
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    # Set the path to different files and folders.
    diff_bot_pkg = get_package_share_directory("diff_bot")
    xacro_path = join(diff_bot_pkg, "urdf", "diff_bot.urdf.xacro")
    rviz_config_file_path = join(diff_bot_pkg, "rviz/diff_bot_viz.rviz")

    # Declare Launch Arguments

    # ROBOT SPAWN POSITION X,Y,Yaw
    declare_position_x_param = DeclareLaunchArgument(
        name="position_x",
        default_value="0.0",
    )
    declare_position_y_param = DeclareLaunchArgument(
        name="position_y",
        default_value="0.0",
    )
    declare_orientation_yaw_param = DeclareLaunchArgument(
        name="orientation_yaw",
        default_value="0.0",
    )
    declare_robot_namespace_param = DeclareLaunchArgument(
        name="robot_namespace",
        default_value="",
    )
    declare_use_wheel_encoders_param = DeclareLaunchArgument(
        name="use_wheel_encoders",
        default_value="true",
    )
    declare_odom_tf_param = DeclareLaunchArgument(
        name="publish_odom_tf",
        default_value="false",
    )
    declare_use_two_d_lidar_param = DeclareLaunchArgument(
        name="use_two_d_lidar",
        default_value="true",
    )
    declare_use_three_d_lidar_param = DeclareLaunchArgument(
        name="use_three_d_lidar",
        default_value="true",
    )
    declare_use_imu_param = DeclareLaunchArgument(
        name="use_imu",
        default_value="true",
    )
    declare_use_gps_param = DeclareLaunchArgument(
        name="use_gps",
        default_value="true",
    )
    declare_use_depth_camera_param = DeclareLaunchArgument(
        name="use_depth_camera",
        default_value="true",
    )
    declare_publish_ground_truth_param = DeclareLaunchArgument(
        name="publish_ground_truth",
        default_value="true",
    )

    # Launch Configurations
    position_x = LaunchConfiguration("position_x")
    position_y = LaunchConfiguration("position_y")
    orientation_yaw = LaunchConfiguration("orientation_yaw")
    robot_namespace = LaunchConfiguration("robot_namespace")
    publish_odom_tf = LaunchConfiguration("publish_odom_tf")
    use_wheel_encoders = LaunchConfiguration("use_wheel_encoders")
    use_two_d_lidar = LaunchConfiguration("use_two_d_lidar")
    use_three_d_lidar = LaunchConfiguration("use_three_d_lidar")
    use_imu = LaunchConfiguration("use_imu")
    use_gps = LaunchConfiguration("use_gps")
    use_depth_camera = LaunchConfiguration("use_depth_camera")
    publish_ground_truth = LaunchConfiguration("publish_ground_truth")

    start_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {"use_sim_time": False},
            {
                "robot_description": ParameterValue(
                    Command(
                        [
                            "xacro ",
                            xacro_path,
                            " sim_gazebo:=true",
                            " robot_namespace:=",
                            robot_namespace,
                            " use_wheel_encoders:=",
                            use_wheel_encoders,
                            " publish_odom_tf:=",
                            publish_odom_tf,
                            " use_two_d_lidar:=",
                            use_two_d_lidar,
                            " use_three_d_lidar:=",
                            use_three_d_lidar,
                            " use_imu:=",
                            use_imu,
                            " use_gps:=",
                            use_gps,
                            " use_depth_camera:=",
                            use_depth_camera,
                            " publish_ground_truth:=",
                            publish_ground_truth,
                        ]
                    ),
                    value_type=str,
                )
            },
        ],
        remappings=[
            (
                "/joint_states",
                PythonExpression(['"', robot_namespace, '/joint_states"']),
            )
        ],
    )

    # Launch the spawn_entity node to spawn the robot in Gazebo
    spawn_entity = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        output="screen",
        arguments=[
            "-topic",
            "/robot_description",
            "-entity",
            PythonExpression(['"', robot_namespace, '_robot"']),
            "-z",
            "3.5",
            "-x",
            position_x,
            "-y",
            position_y,
            "-Y",
            orientation_yaw,
        ],
    )

    start_rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config_file_path],
    )

    start_gps_republisher = Node(
        package="copernicus_localization",
        executable="gps_republisher",
        name="gps_republisher",
        parameters=[
            {"input_topic": "/gps"},
            {"output_topic": "/gps_data"},
            {"output_frame_id": "gps"},
        ],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    ld.add_action(declare_position_x_param)
    ld.add_action(declare_position_y_param)
    ld.add_action(declare_orientation_yaw_param)
    ld.add_action(declare_robot_namespace_param)
    ld.add_action(declare_use_wheel_encoders_param)
    ld.add_action(declare_odom_tf_param)
    ld.add_action(declare_use_two_d_lidar_param)
    ld.add_action(declare_use_three_d_lidar_param)
    ld.add_action(declare_use_imu_param)
    ld.add_action(declare_use_gps_param)
    ld.add_action(declare_use_depth_camera_param)
    ld.add_action(declare_publish_ground_truth_param)

    # Add any actions
    ld.add_action(start_robot_state_publisher)
    ld.add_action(spawn_entity)
    ld.add_action(start_gps_republisher)
    # ld.add_action(start_rviz)

    return ld
