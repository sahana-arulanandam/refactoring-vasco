#!/usr/bin/env python3

from os.path import join
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, AppendEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    diff_bot_share = get_package_share_directory('diff_bot')
    diff_bot_localization_share = get_package_share_directory('diff_bot_localization')
    gazebo_share = get_package_share_directory('gazebo_ros')

    # Launch Configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    world_file = LaunchConfiguration('world_file')
    gui = LaunchConfiguration('gui')
    verbose = LaunchConfiguration('verbose')
    use_local_ekf = LaunchConfiguration('use_local_ekf')
    use_global_ekf = LaunchConfiguration('use_global_ekf')
    use_localization_rviz = LaunchConfiguration('use_localization_rviz')
    use_datum = LaunchConfiguration('use_datum')

    # Declare Launch Arguments
    declare_world_file = DeclareLaunchArgument(
        'world_file',
        default_value=join(diff_bot_share, 'worlds', 'baylands/baylands.world'),
        description='Path to the world file (relative to worlds/ dir or absolute)'
    )
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    declare_gui = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch Gazebo GUI'
    )
    declare_verbose = DeclareLaunchArgument(
        'verbose',
        default_value='false',
        description='Verbose Gazebo output'
    )
    declare_local_ekf = DeclareLaunchArgument(
        'use_local_ekf',
        default_value='True',
        description='Enable local EKF'
    )
    declare_global_ekf = DeclareLaunchArgument(
        'use_global_ekf',
        default_value='True',
        description='Enable global EKF'
    )
    declare_localization_rviz = DeclareLaunchArgument(
        'use_localization_rviz',
        default_value='True',
        description='Enable RViz'
    )
    declare_use_datum = DeclareLaunchArgument(
        'use_datum',
        default_value='True',
        description='Enable "wait_for_datum" parameter for navsat transform node'
    )

    # Actions
    set_gazebo_resource_path = SetEnvironmentVariable(
        name='GAZEBO_RESOURCE_PATH',
        value='/usr/share/gazebo-11:' + join(diff_bot_share, 'worlds')
    )

    append_gazebo_model_path = AppendEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=join(diff_bot_share, 'models')
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(gazebo_share, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': world_file,
            'gui': gui,
            'verbose': verbose,
        }.items()
    )

    spawn_diff_bot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(diff_bot_share, 'launch', 'diff_bot_gazebo_spawn.launch.py')),
    )

    diff_bot_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(diff_bot_localization_share, 'launch', 'diff_bot_localization.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_local_ekf': use_local_ekf,
            'use_global_ekf': use_global_ekf,
            'use_datum': use_datum,
            'use_localization_rviz': use_localization_rviz,
        }.items()
    )

    # Launch Description
    ld = LaunchDescription()

    ld.add_action(set_gazebo_resource_path)
    ld.add_action(append_gazebo_model_path)

    ld.add_action(declare_world_file)
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_gui)
    ld.add_action(declare_verbose)
    ld.add_action(declare_local_ekf)
    ld.add_action(declare_global_ekf)
    ld.add_action(declare_localization_rviz)
    ld.add_action(declare_use_datum)

    ld.add_action(gazebo)
    ld.add_action(spawn_diff_bot)
    ld.add_action(diff_bot_localization)

    return ld