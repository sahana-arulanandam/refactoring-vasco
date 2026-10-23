#!/usr/bin/python3

from os.path import join
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    pkg_share = FindPackageShare(package='copernicus_description').find('copernicus_description')
    default_urdf_path = join(pkg_share, 'urdf/copernicus_custom.xacro')
    #default_urdf_path = join(pkg_share, 'urdf/test_robot/robot.urdf.xacro')
    rviz_config_file = join(pkg_share, 'rviz_params/copernicus.rviz')
    

    # Launch configuration variables specific to simulation
    use_sim_time = LaunchConfiguration('use_sim_time')

    um7_imu = LaunchConfiguration("um7_imu", default=False)
    wit_wt901c_imu = LaunchConfiguration("wit_wt901c_imu", default=False)
    sick_lms151 = LaunchConfiguration("sick_lms151", default=False)
    hokuyo_ust_10lx = LaunchConfiguration("hokuyo_ust-10lx", default=False)
    rplidar = LaunchConfiguration("rplidar", default=True)
    

    # Declare the launch arguments  
    declare_urdf_path_cmd = DeclareLaunchArgument(
        name='model', 
        default_value=default_urdf_path, 
        description='Absolute path to robot urdf file')
        
        
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='False',
        description='Use simulation (Gazebo) clock if true')
    
    


    # Specify the actions

    start_robot_state_publisher_cmd = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[
                    {'use_sim_time': use_sim_time,
                        'robot_description': Command( \
                    ['xacro ', join(default_urdf_path),
                    # ' um7_imu:=', um7_imu,
                    # ' imu_enabled:=', wit_wt901c_imu,
                    # ' sick_lms151:=', sick_lms151,
                    # ' hokuyo_ust-10lx:=', hokuyo_ust_10lx,
                    # ' rplidar:=', rplidar,
                    ])
                    }]
    )

    start_joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher"
    )

    start_rviz_cmd = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file])



    # Create the launch description and populate
    ld = LaunchDescription()


    # Declare the launch options
    ld.add_action(declare_urdf_path_cmd)
    ld.add_action(declare_use_sim_time_cmd)


    # Add any actions
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_joint_state_publisher)
    ld.add_action(start_rviz_cmd)


    return ld
