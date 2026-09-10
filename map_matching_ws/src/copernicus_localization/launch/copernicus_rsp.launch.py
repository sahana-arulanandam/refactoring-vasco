#!/usr/bin/env python3

from os.path import join
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command


def generate_launch_description():

    description_pkg = get_package_share_directory("copernicus_description")
    xacro_path = join(description_pkg, 'urdf', 'copernicus_custom.xacro')

    # ── Robot State Publisher ─────────────────────────────────────────────────
    # Reads the URDF, subscribes to /joint_states, and broadcasts the full
    # TF tree (base_link → wheels, sensors, etc.).
    # use_sim_time MUST be True when playing a bag with --clock, otherwise
    # RSP publishes TF at wall-clock time and RViz can't match timestamps.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': Command(['xacro ', xacro_path])},
            {'use_sim_time': True},
        ]
    )

    # ── Joint State Publisher ─────────────────────────────────────────────────
    # The Copernicus URDF has 4 continuous wheel joints:
    #   front_right_wheel_joint, front_left_wheel_joint,
    #   back_right_wheel_joint,  back_left_wheel_joint
    #
    # robot_state_publisher CANNOT compute TF for these without /joint_states.
    # Without their TF, RViz reports:
    #   "No transform from [front_right_wheel] to [map]"
    #   "Errors loading geometries: ..."
    # because it can't place the wheel .dae meshes.
    #
    # If /joint_states IS in the bag, this node's output is overridden by the
    # bag's recorded values — no conflict.
    # If /joint_states is NOT in the bag, this node publishes zero-velocity
    # joint states so wheels appear at their neutral (folded-down) position.
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            # Publish at the same rate as the bag clock so RViz transforms
            # stay fresh and don't time out.
            {'rate': 30.0},
        ]
    )

    ld = LaunchDescription()
    ld.add_action(robot_state_publisher)
    ld.add_action(joint_state_publisher)
    return ld
